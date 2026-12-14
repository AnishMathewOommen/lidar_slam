"""Surface displacement between two sessions of a long-term map store.

How far the surfaces seen in one session (``from``) have moved by another (``to``), measured
along the local surface normal, as in M3C2 (Lague et al., 2013). Both sessions are thinned to
POINT_LEAF_M voxels; core points on a grid of the
``from`` session that lie on a surface (curvature at most MAX_CURVATURE within NORMAL_RADIUS_M,
which leaves out foliage and clutter); at each, the normal from those points; the mean
position of each session's points in a cylinder along it (radius CYLINDER_RADIUS_M, half length
CYLINDER_HALF_M); the displacement is the ``to`` mean minus the ``from`` mean along the normal
(positive: along the normal, which points up on surfaces facing up or down and towards +x,
or +y along x = 0, on walls; see :func:`_orient`).

Each displacement has a level of detection at 95%:
``1.96 * sqrt(s_from^2 / n_from + s_to^2 / n_to) + registration``, where s and n are the spread
along the normal and the count of each session's points in the cylinder, and ``registration`` is
how well the two sessions are aligned: by default 1.96 times the robust spread (1.4826 MAD) of
all the displacements, which assumes most of the mapped surface has not moved. A displacement
larger than its level of detection is significant.

The sessions' alignment in the store is good to about a decimetre and varies along the paths. As
is usual before M3C2, the ``to`` session is re-aligned locally: one translation per TILE_M tile,
fitted robustly to the displacements of the tile's cores (:func:`_tile_shifts`). A movement that
covers a whole tile would be taken as misalignment.

Upward-facing core points (normal z above UP_Z) also give a volume (:func:`volume_squares`): per
CORE_SPACING_M square in plan, the mean displacement of its up-facing cores that are
significant (0 where none is) times the square's area is a fill (positive) or a cut (negative);
a square without an up-facing core within FILL_SQUARES squares of ones with takes their mean,
so that the small holes of a surface count; the squares are summed per CELL_M cell.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

CORE_SPACING_M = 0.5
NORMAL_RADIUS_M = 1.0
CYLINDER_RADIUS_M = 0.5
CYLINDER_HALF_M = 2.0
MIN_POINTS = 5
UP_Z = 0.8
CELL_M = 5.0
FILL_SQUARES = 2  # holes up to this many squares from a covered one take their neighbours' mean
MAX_CURVATURE = 0.02  # smallest over summed eigenvalues: a core must lie on a surface, not foliage
HUBER_M = 0.03  # re-alignment residuals beyond this are down-weighted (what moved)
ICP_TILE_M = 30.0  # the to session is re-aligned by one rigid transform per tile (0: off)
ICP_MARGIN_M = 5.0
ICP_LEAF_M = 0.2
ICP_ITERATIONS = 20
TILE_M = 30.0  # sessions are re-aligned by one translation per tile (0 turns it off)
POINT_LEAF_M = 0.1  # both sessions are thinned to one point per voxel of this size first
CHUNK = 4096  # cores per neighbour query (bounds memory)


def _voxel(points: np.ndarray, leaf: float) -> np.ndarray:
    _, keep = np.unique(np.floor(points / leaf).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(keep)]


def _chunked(tree, cores, radius):
    """(index, neighbours) of every core, querying CHUNK cores at a time."""
    for start in range(0, len(cores), CHUNK):
        for offset, near in enumerate(tree.query_ball_point(cores[start:start + CHUNK], radius)):
            yield start + offset, near


def _orient(normal: np.ndarray) -> np.ndarray:
    """One sign for a whole surface: up for a surface facing up or down (|z| above 0.3),
    otherwise towards +x (or +y along x = 0), so that a wall's cores agree."""
    if abs(normal[2]) > 0.3:
        return normal if normal[2] > 0 else -normal
    key = normal[0] if abs(normal[0]) > 1e-6 else normal[1]
    return normal if key > 0 else -normal


def _normals(tree, points: np.ndarray, cores: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Unit normals (PCA, smallest eigenvector) at the cores; ``ok`` where enough neighbours."""
    normals = np.full((len(cores), 3), np.nan)
    ok = np.zeros(len(cores), bool)
    for i, near in _chunked(tree, cores, NORMAL_RADIUS_M):
        if len(near) < 10:
            continue
        local = points[near] - points[near].mean(0)
        values, vectors = np.linalg.eigh(local.T @ local)
        if values[0] > MAX_CURVATURE * max(values.sum(), 1e-12):
            continue  # not a surface (vegetation, clutter, edges)
        normals[i] = _orient(vectors[:, 0])
        ok[i] = True
    return normals, ok


def _cylinder(tree, points, cores, normals):
    """Per core: count, mean and spread of the points in its cylinder along the normal."""
    reach = float(np.hypot(CYLINDER_RADIUS_M, CYLINDER_HALF_M))
    count = np.zeros(len(cores), int)
    mean = np.full(len(cores), np.nan)
    spread = np.full(len(cores), np.nan)
    for i, near in _chunked(tree, cores, reach):
        if len(near) < MIN_POINTS:
            continue
        offset = points[near] - cores[i]
        along = offset @ normals[i]
        across = np.linalg.norm(offset - np.outer(along, normals[i]), axis=1)
        inside = (np.abs(along) <= CYLINDER_HALF_M) & (across <= CYLINDER_RADIUS_M)
        if inside.sum() < MIN_POINTS:
            continue
        count[i] = int(inside.sum())
        mean[i] = float(along[inside].mean())
        spread[i] = float(along[inside].std())
    return count, mean, spread


def _batched_normals(points: np.ndarray, k: int = 12):
    """Unit normals and curvature (smallest eigenvalue over their sum) of every point from its
    k nearest neighbours."""
    from scipy.spatial import cKDTree
    _, near = cKDTree(points).query(points, k)
    local = points[near] - points[near].mean(1, keepdims=True)
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', local, local))
    curvature = values[:, 0] / np.maximum(values.sum(1), 1e-12)
    return vectors[:, :, 0], curvature


def _icp(source: np.ndarray, target: np.ndarray, normals: np.ndarray, tree,
         iterations: int = ICP_ITERATIONS) -> np.ndarray:
    """Rigid transform (4 x 4) moving ``source`` onto ``target``: point-to-plane, small-angle
    Gauss-Newton, Huber weights at HUBER_M, pairs within 1 m."""
    transform = np.eye(4)
    moved = source
    for _ in range(iterations):
        distance, index = tree.query(moved, distance_upper_bound=1.0)
        found = np.isfinite(distance)
        if found.sum() < 100:
            break
        p, q, n = moved[found], target[index[found]], normals[index[found]]
        residual = np.einsum('ij,ij->i', p - q, n)
        weights = np.minimum(1.0, HUBER_M / np.maximum(np.abs(residual), 1e-9))
        jacobian = np.c_[np.cross(p, n), n]
        root = np.sqrt(weights)[:, None]
        step = np.linalg.lstsq(jacobian * root, -residual * root[:, 0], rcond=1e-6)[0]
        from scipy.spatial.transform import Rotation
        update = np.eye(4)
        update[:3, :3] = Rotation.from_rotvec(step[:3]).as_matrix()
        update[:3, 3] = step[3:]
        transform = update @ transform
        moved = source @ transform[:3, :3].T + transform[:3, 3]
        if np.linalg.norm(step) < 1e-5:
            break
    return transform


def realign(from_points: np.ndarray, to_points: np.ndarray) -> tuple[np.ndarray, list]:
    """The ``to`` points re-aligned onto the ``from`` points by one rigid transform per
    ICP_TILE_M tile (XY), fitted by point-to-plane ICP on the surface points (curvature at most
    MAX_CURVATURE) of both within ICP_MARGIN_M of the tile. What moved locally is down-weighted
    (Huber); a movement that covers a whole tile is taken as misalignment. Returns the points and
    each tile's transform."""
    from scipy.spatial import cKDTree
    target = _voxel(from_points, ICP_LEAF_M)
    normals, curvature = _batched_normals(target)
    target, normals = target[curvature <= MAX_CURVATURE], normals[curvature <= MAX_CURVATURE]
    source_all = _voxel(to_points, ICP_LEAF_M)
    _, source_curvature = _batched_normals(source_all)
    source_all = source_all[source_curvature <= MAX_CURVATURE]
    out = to_points.copy()
    tiles = np.floor(to_points[:, :2] / ICP_TILE_M).astype(np.int64)
    transforms = []
    for tile in np.unique(tiles, axis=0):
        lo, hi = tile * ICP_TILE_M - ICP_MARGIN_M, (tile + 1) * ICP_TILE_M + ICP_MARGIN_M
        in_target = np.all((target[:, :2] >= lo) & (target[:, :2] < hi), axis=1)
        in_source = np.all((source_all[:, :2] >= lo) & (source_all[:, :2] < hi), axis=1)
        if in_target.sum() < 500 or in_source.sum() < 500:
            continue
        transform = _icp(source_all[in_source], target[in_target], normals[in_target],
                         cKDTree(target[in_target]))
        members = np.all(tiles == tile, axis=1)
        out[members] = to_points[members] @ transform[:3, :3].T + transform[:3, 3]
        transforms.append({'tile': tile.tolist(), 'transform': transform.round(6).tolist()})
    return out, transforms


def _tile_shifts(cores, normals, distance, iterations: int = 10):
    """Per TILE_M tile (XY), the translation t of the ``to`` session that best explains the
    displacements (d ~ n . t, Huber-weighted at HUBER_M, so that what moved locally does not pull
    it): what is left of the sessions' misalignment there. Along a direction no normal of the
    tile constrains, t stays 0 (least squares of minimum norm); tiles with fewer than 50 cores
    keep t = 0."""
    shift = np.zeros((len(cores), 3))
    tiles = np.floor(cores[:, :2] / TILE_M).astype(np.int64)
    _, inverse = np.unique(tiles, axis=0, return_inverse=True)
    for tile in range(inverse.max() + 1):
        members = np.where(inverse.ravel() == tile)[0]
        if len(members) < 50:
            continue
        n, d = normals[members], distance[members]
        weights = np.ones(len(members))
        for _ in range(iterations):
            root = np.sqrt(weights)[:, None]
            t = np.linalg.lstsq(n * root, d * root[:, 0], rcond=0.1)[0]
            residual = np.abs(n @ t - d)
            weights = np.minimum(1.0, HUBER_M / np.maximum(residual, 1e-9))
        shift[members] = t
    return shift


def displacement(from_points: np.ndarray, to_points: np.ndarray,
                 registration: float | None = None) -> dict[str, np.ndarray | float]:
    """M3C2 displacements of ``to_points`` against ``from_points`` (N x 3, one frame)."""
    from scipy.spatial import cKDTree

    from_points = _voxel(np.asarray(from_points, dtype=float), POINT_LEAF_M)
    to_points = _voxel(np.asarray(to_points, dtype=float), POINT_LEAF_M)
    if ICP_TILE_M > 0:
        to_points, _ = realign(from_points, to_points)
    cores = _voxel(from_points, CORE_SPACING_M)
    from_tree, to_tree = cKDTree(from_points), cKDTree(to_points)
    normals, ok = _normals(from_tree, from_points, cores)
    cores, normals = cores[ok], normals[ok]
    n_from, mean_from, s_from = _cylinder(from_tree, from_points, cores, normals)
    n_to, mean_to, s_to = _cylinder(to_tree, to_points, cores, normals)
    seen = (n_from >= MIN_POINTS) & (n_to >= MIN_POINTS)
    cores, normals = cores[seen], normals[seen]
    n_from, mean_from, s_from = n_from[seen], mean_from[seen], s_from[seen]
    n_to, mean_to, s_to = n_to[seen], mean_to[seen], s_to[seen]
    distance = mean_to - mean_from
    shift = np.zeros((len(distance), 3))
    if TILE_M > 0 and len(distance):
        shift = _tile_shifts(cores, normals, distance)
        distance = distance - np.einsum('ij,ij->i', normals, shift)
    if registration is None:
        median = np.median(distance) if len(distance) else 0.0
        registration = float(1.96 * 1.4826 * np.median(np.abs(distance - median))) if len(
            distance) else 0.0
    lod = 1.96 * np.sqrt(s_from ** 2 / n_from + s_to ** 2 / n_to) + registration
    return {'cores': cores, 'normals': normals, 'distance': distance, 'lod': lod,
            'tile_shift': shift,
            'significant': np.abs(distance) > lod, 'n_from': n_from, 'n_to': n_to,
            'registration': float(registration)}


def volume_squares(result: dict[str, Any], significant_only: bool = True
                   ) -> dict[tuple[int, int], float]:
    """Plan square (CORE_SPACING_M) -> displacement for the volume: the mean significant
    displacement of its up-facing cores (0 where none is significant), and for a square without
    an up-facing core but with covered squares within FILL_SQUARES, the mean of those."""
    up = result['normals'][:, 2] > UP_Z
    keys = np.floor(result['cores'][up][:, :2] / CORE_SPACING_M).astype(np.int64)
    values = np.where(result['significant'][up] | (not significant_only),
                      result['distance'][up], 0.0)
    sums: dict[tuple[int, int], list[float]] = {}
    for key, value in zip(map(tuple, keys.tolist()), values.tolist()):
        entry = sums.setdefault(key, [0.0, 0])
        entry[0] += value
        entry[1] += 1
    covered = {key: total / count for key, (total, count) in sums.items()}
    filled = dict(covered)
    if FILL_SQUARES > 0:
        reach = range(-FILL_SQUARES, FILL_SQUARES + 1)
        candidates = {(x + dx, y + dy) for x, y in covered for dx in reach for dy in reach}
        for key in candidates - covered.keys():
            near = [covered[(key[0] + dx, key[1] + dy)] for dx in reach for dy in reach
                    if (key[0] + dx, key[1] + dy) in covered]
            # Only holes: covered squares on opposite sides, not the margin of a surface.
            sides = {(np.sign(dx), np.sign(dy)) for dx in reach for dy in reach
                     if (key[0] + dx, key[1] + dy) in covered}
            if any((-a, -b) in sides for a, b in sides if (a, b) != (0, 0)):
                filled[key] = float(np.mean(near))
    return filled


def summarize(result: dict[str, Any]) -> dict[str, Any]:
    """Counts, the distribution of displacements and the cut and fill volumes per cell."""
    distance, significant = result['distance'], result['significant']
    up = result['normals'][:, 2] > UP_Z
    area = CORE_SPACING_M ** 2
    cells: dict[tuple[int, int], list[float]] = {}
    for (sx, sy), d in volume_squares(result).items():
        if d == 0:
            continue
        key = (int(np.floor(sx * CORE_SPACING_M / CELL_M)), int(np.floor(sy * CORE_SPACING_M / CELL_M)))
        entry = cells.setdefault(key, [0.0, 0.0, 0])
        entry[0 if d > 0 else 1] += d * area
        entry[2] += 1
    return {
        'core_points': int(len(distance)),
        'registration_m': round(result['registration'], 4),
        'median_lod_m': round(float(np.median(result['lod'])), 4) if len(distance) else None,
        'significant_share': round(float(significant.mean()), 4) if len(distance) else None,
        'significant_up_share': round(float(significant[up].mean()), 4) if up.any() else None,
        'abs_distance_p50_p95_m': ([round(float(v), 4) for v in
                                    np.percentile(np.abs(distance), [50, 95])]
                                   if len(distance) else None),
        'fill_m3': round(sum(c[0] for c in cells.values()), 2),
        'cut_m3': round(sum(c[1] for c in cells.values()), 2),
        'cells': [{'x': k[0] * CELL_M, 'y': k[1] * CELL_M, 'fill_m3': round(v[0], 3),
                   'cut_m3': round(v[1], 3), 'squares': v[2]}
                  for k, v in sorted(cells.items())],
    }


def session_points(store, session_ids: list[str]) -> dict[str, np.ndarray]:
    """Each named session's points in the store frame (all its points, removed or not)."""
    points = store.points()
    index = {entry['id']: i for i, entry in enumerate(store.sessions)}
    return {sid: points['xyz'][points['session'] == index[sid]].astype(np.float64)
            for sid in session_ids}


def write(result: dict[str, Any], summary: dict[str, Any], out: str | Path) -> None:
    """``displacement.npz`` (cores, normals, distance, lod, significant), ``summary.json``,
    ``cells.csv`` and ``displacement.pcd`` (x y z distance lod significant, ASCII) in ``out``."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / 'displacement.npz', **{
        k: v for k, v in result.items() if isinstance(v, np.ndarray)})
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (out / 'cells.csv').open('w') as handle:
        handle.write('x,y,fill_m3,cut_m3,squares\n')
        for c in summary['cells']:
            handle.write(f"{c['x']},{c['y']},{c['fill_m3']},{c['cut_m3']},{c['squares']}\n")
    n = len(result['distance'])
    with (out / 'displacement.pcd').open('w') as handle:
        handle.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z distance lod significant\n'
                     'SIZE 4 4 4 4 4 4\nTYPE F F F F F F\nCOUNT 1 1 1 1 1 1\n'
                     f'WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA ascii\n')
        rows = np.c_[result['cores'], result['distance'], result['lod'],
                     result['significant'].astype(float)]
        np.savetxt(handle, rows, fmt='%.4f')
