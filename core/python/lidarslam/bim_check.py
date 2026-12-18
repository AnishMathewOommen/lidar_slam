"""A building model (IFC) made from a map, checked: on its own, against the map's points, and
against a reference model (a design, or a benchmark's model of the same building).

* On its own (``model``): what it holds by type, its storeys and their elevations, GlobalIds that
  are malformed or used twice, elements in no storey, openings voiding nothing and doors or windows
  filling no opening, bodies that are not closed (an edge some solid of the element leaves open;
  solids touching along an edge do not count), elements that overlap (by their bodies where they
  are closed, else their convex hulls; a door or window in the opening of its own wall does not
  count), spaces that overlap, and each space's floor area and height.
* Against the map's points (``against_points``): each point's distance to the nearest element
  surface (as the browser app's design check), per element how far its points are, how much of
  each element's largest faces some point lies near (``coverage``, within ``support``: is it where
  the map says) and within the wider ``presence`` (is it there at all): an element no point lies
  near even then was made up.
* Against a reference model (``against_reference``): the ISPRS indoor modelling benchmark's wall
  measures (how far our walls' axes lie from the reference walls' bodies, sampled every 10 cm, and
  how much of the reference walls' axes ours cover within half its thickness plus 20 cm), walls
  found and missed, storey elevations, spaces, and the surfaces' precision, recall and F-score.

numpy and scipy only (no IfcOpenShell). BSD-2-Clause.
"""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any

import numpy as np

from lidarslam import quality_common as qc
from lidarslam.ifc_read import read_ifc_file

DEFAULTS = {
    'tolerance': 0.05,  # m, a point this near its element is as modelled
    'reach': 0.5,  # m, a point farther than this from every element is not explained by the model
    'support': 0.05,  # m, an element surface with a map point this near is supported
    'presence': 0.20,  # m, an element surface with a map point this near is there (if misplaced)
    'spacing': 0.05,  # m, points spread over surfaces this far apart
    'unsupported': 0.10,  # an element whose best face is present less than this is unsupported
    'clash': 0.05,  # two elements sharing this much of the smaller one's volume clash
    'taus': (0.05, 0.10, 0.20),  # m, thresholds of the surface precision and recall (reference)
    'wall_taus': (0.10, 0.20),  # m, thresholds of the wall axis distances (reference)
    'wall_cover': 0.20,  # m, a reference axis point is covered within half its thickness + this
    'axis_step': 0.10,  # m, wall axes sampled this far apart
    'matched': 0.5,  # a wall is found (or finds) when this share of its axis is
    'voxel': 0.0,  # m, the map's points thinned to one per cube this size first (0: all)
}
WALL_TYPES = frozenset({'IFCWALL', 'IFCWALLSTANDARDCASE', 'IFCWALLELEMENTEDCASE', 'IFCCURTAINWALL'})
FILLING_TYPES = frozenset({'IFCDOOR', 'IFCWINDOW', 'IFCDOORSTANDARDCASE', 'IFCWINDOWSTANDARDCASE'})
_GUID = re.compile(r'^[0-3][0-9A-Za-z_$]{21}$')


# ----------------------------------------------------------------------------- shapes ---
def _vertices(tris: np.ndarray) -> np.ndarray:
    return np.unique(np.round(tris.reshape(-1, 3), 9), axis=0)


def closed_body(tris: np.ndarray) -> bool:
    """Every edge shared by an even number of triangles (corners welded at 1 um).

    An element is often several solids (a window's frame, sash and pane) touching along edges: such
    an edge has four triangles, which is still closed. An odd count is an edge some solid leaves
    open.
    """
    if len(tris) == 0:
        return False
    _, inverse = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0, return_inverse=True)
    f = inverse.reshape(-1, 3)
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    return bool(np.all(counts % 2 == 0))


def _wound_consistently(tris: np.ndarray) -> bool:
    """Every edge (corners welded at 1 um) run as often from one end as from the other."""
    _, inverse = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0, return_inverse=True)
    f = inverse.reshape(-1, 3)
    half = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    half = half[half[:, 0] != half[:, 1]]
    forward = half[:, 0] < half[:, 1]
    edges, at = np.unique(np.sort(half, axis=1), axis=0, return_inverse=True)
    balance = np.bincount(at.ravel(), weights=np.where(forward, 1.0, -1.0), minlength=len(edges))
    return bool(np.all(balance == 0))


def body_volume(tris: np.ndarray) -> float:
    """A closed body's volume, whichever way its triangles wind.

    The divergence sum needs every triangle facing out, which a writer need not do (bim_export.py
    winds a box's top as its bottom). A body whose every edge is run as often one way as the other
    is summed as it is. Otherwise its triangles are wound as their neighbours across edges of two
    triangles, and each such patch is turned to face out by the test that decides what is inside
    (``inside_body``): a point just in front of its largest triangle must be outside.
    """
    if len(tris) == 0:
        return 0.0
    o = tris.reshape(-1, 3).mean(axis=0)
    a, b, c = tris[:, 0] - o, tris[:, 1] - o, tris[:, 2] - o
    signed = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
    if _wound_consistently(tris):
        return abs(float(signed.sum()))
    _, inverse = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0, return_inverse=True)
    f = inverse.reshape(-1, 3)
    n = len(f)
    half = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    owner = np.tile(np.arange(n), 3)
    real = half[:, 0] != half[:, 1]
    half, owner = half[real], owner[real]
    _, edge, counts = np.unique(np.sort(half, axis=1), axis=0, return_inverse=True,
                                return_counts=True)
    order = np.argsort(edge.ravel(), kind='stable')
    pairs = order[np.repeat(counts == 2, counts)].reshape(-1, 2)
    neighbours: list[list[tuple[int, bool]]] = [[] for _ in range(n)]
    for h1, h2 in pairs.tolist():
        same = bool(half[h1, 0] == half[h2, 0])  # run the same way: one of the two is wound back
        neighbours[owner[h1]].append((int(owner[h2]), same))
        neighbours[owner[h2]].append((int(owner[h1]), same))
    flip = np.zeros(n, bool)
    patch = np.full(n, -1)
    for start in range(n):
        if patch[start] >= 0:
            continue
        patch[start] = start
        stack = [start]
        while stack:
            k = stack.pop()
            for m, same in neighbours[k]:
                if patch[m] < 0:
                    patch[m], flip[m] = start, flip[k] ^ same
                    stack.append(m)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normal, axis=1)
    normal = np.where(flip[:, None], -normal, normal)
    heads = np.unique(patch)
    largest = np.full(n, -1)
    for k in np.argsort(length):  # the last written is the largest
        largest[patch[k]] = k
    probe_at = largest[heads]
    probe_at = probe_at[length[probe_at] > 1e-12]
    out = np.ones(n)
    if len(probe_at):
        probe = (tris[probe_at].mean(axis=1)
                 + 1e-5 * normal[probe_at] / length[probe_at, None])
        inward = inside_body(probe, tris)
        turn = np.zeros(n, bool)
        turn[patch[probe_at]] = inward
        out = np.where(turn[patch], -1.0, 1.0)
    return abs(float((out * np.where(flip, -signed, signed)).sum()))


def inside_body(p: np.ndarray, tris: np.ndarray, budget: int = 2_000_000) -> np.ndarray:
    """Points inside a closed body: an odd number of its triangles above each point (a +z ray).

    The points are moved off the triangles' edges by a fraction of a micrometre first.
    """
    q = p + np.array([1.3e-7, 2.9e-7, 0.0])
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    d = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    upright = np.abs(d) > 1e-14  # triangles seen edge-on from above cannot be crossed
    a, b, c, d = a[upright], b[upright], c[upright], d[upright]
    out = np.zeros(len(q), bool)
    if len(d) == 0:
        return out
    chunk = max(1, budget // len(d))
    for s in range(0, len(q), chunk):
        x, y, z = (q[s:s + chunk, k, None] for k in range(3))
        u = ((b[:, 0] - x) * (c[:, 1] - y) - (c[:, 0] - x) * (b[:, 1] - y)) / d
        v = ((c[:, 0] - x) * (a[:, 1] - y) - (a[:, 0] - x) * (c[:, 1] - y)) / d
        w = 1 - u - v
        above = u * a[:, 2] + v * b[:, 2] + w * c[:, 2] > z
        out[s:s + chunk] = ((u >= 0) & (v >= 0) & (w >= 0) & above).sum(axis=1) % 2 == 1
    return out


class _Hull:
    """An element's convex hull (its half spaces, box and volume; None when flat), and its body.

    A closed body decides what is inside it and gives its volume; the hull, which holds an
    L-shaped slab's whole bounding corner, only screens. An open body falls back to the hull.
    """

    def __init__(self, tris: np.ndarray) -> None:
        from scipy.spatial import ConvexHull, QhullError

        v = _vertices(tris)
        self.lo, self.hi = v.min(axis=0), v.max(axis=0)
        try:
            hull = ConvexHull(v)
            self.equations = hull.equations
            self.volume = float(hull.volume)
        except (QhullError, ValueError):
            self.equations = None
            self.volume = 0.0
        self.tris = tris
        self.body_closed = closed_body(tris)
        self.closed = self.equations is not None and self.body_closed
        if self.closed:
            self.volume = body_volume(tris)

    def inside(self, p: np.ndarray, margin: float = 1e-9) -> np.ndarray:
        if self.equations is None:
            return np.zeros(len(p), bool)
        out = np.all(p @ self.equations[:, :3].T + self.equations[:, 3] <= margin, axis=1)
        if self.closed and out.any():
            out[out] = inside_body(p[out], self.tris)
        return out


def _overlap(a: _Hull, b: _Hull, cells: int = 40_000) -> float:
    """The volume the two share (counted on a grid over their boxes' overlap)."""
    lo, hi = np.maximum(a.lo, b.lo), np.minimum(a.hi, b.hi)
    size = hi - lo
    if np.any(size <= 1e-9) or a.equations is None or b.equations is None:
        return 0.0
    n = _grid_shape(size, cells)
    step = size / n
    axes = [lo[k] + (np.arange(n[k]) + 0.5) * step[k] for k in range(3)]
    # In chunks, so memory stays bounded (a hull can have hundreds of faces).
    count, total = 0, int(np.prod(n))
    for start in range(0, total, 50_000):
        i, j, k = np.unravel_index(np.arange(start, min(start + 50_000, total)), tuple(n))
        grid = np.column_stack([axes[0][i], axes[1][j], axes[2][k]])
        inside = a.inside(grid)
        if inside.any():
            count += int(b.inside(grid[inside]).sum())
    return float(count * np.prod(step))


def _grid_shape(size: np.ndarray, cells: int) -> np.ndarray:
    """Cells per axis, about `cells` in all; an axis thinner than a cell gets one cell.

    Sizing all three axes from the box volume alone gives a contact a micrometre thick (two
    faces touching) tens of millions of cells across the other two axes.
    """
    n = np.ones(3, int)
    free = np.ones(3, bool)
    while free.any():
        cell = (float(np.prod(size[free])) / cells) ** (1 / int(free.sum()))
        thin = free & (size < cell)
        if not thin.any():
            n[free] = np.maximum(1, np.round(size[free] / cell)).astype(int)
            break
        free &= ~thin
    return n


def _faces(tris: np.ndarray) -> list[np.ndarray]:
    """An element's triangles grouped into flat faces (same normal and plane), largest first."""
    areas = qc.triangle_areas(tris)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norms = np.linalg.norm(n, axis=1)
    keep = norms > 1e-12
    unit = np.zeros_like(n)
    unit[keep] = n[keep] / norms[keep, None]
    offset = np.einsum('ij,ij->i', unit, tris[:, 0])
    groups: list[list[int]] = []
    heads: list[tuple[np.ndarray, float]] = []
    for t in np.argsort(-areas):
        if not keep[t]:
            continue
        for g, (normal, d) in enumerate(heads):
            if float(normal @ unit[t]) > 0.995 and abs(d - offset[t]) < 0.01:
                groups[g].append(int(t))
                break
        else:
            groups.append([int(t)])
            heads.append((unit[t], float(offset[t])))
    faces = [np.asarray(g) for g in groups]
    faces.sort(key=lambda g: -float(areas[g].sum()))
    return faces


def wall_axis(tris: np.ndarray) -> dict[str, Any]:
    """A wall's axis from its body: the long direction of its footprint (seen from above), its
    length, thickness, centre line and height range."""
    v = _vertices(tris)
    xy = v[:, :2]
    centre = xy.mean(axis=0)
    cov = np.cov((xy - centre).T) if len(xy) > 1 else np.eye(2)
    w, vec = np.linalg.eigh(cov)
    u = vec[:, int(np.argmax(w))]
    across = np.array([-u[1], u[0]])
    s, t = (xy - centre) @ u, (xy - centre) @ across
    mid_t = (t.min() + t.max()) / 2
    start = centre + s.min() * u + mid_t * across
    end = centre + s.max() * u + mid_t * across
    return {'start': start, 'end': end, 'length': float(s.max() - s.min()),
            'thickness': float(t.max() - t.min()), 'z0': float(v[:, 2].min()),
            'z1': float(v[:, 2].max()), 'u': u, 'across': across}


def _axis_samples(axis: dict[str, Any], step: float) -> np.ndarray:
    n = max(1, int(math.floor(axis['length'] / step)) + 1)
    k = (np.arange(n) + 0.5) / n
    return axis['start'] + k[:, None] * (axis['end'] - axis['start'])


def _segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """2-D distances, points (N, 2) to segments (M, 2)-(M, 2): (N, M)."""
    d = b - a
    dd = np.einsum('ij,ij->i', d, d)
    t = np.clip(np.einsum('nmj,mj->nm', p[:, None, :] - a[None], d) / np.where(dd > 0, dd, 1), 0, 1)
    nearest = a[None] + t[..., None] * d[None]
    return np.linalg.norm(p[:, None, :] - nearest, axis=-1)


def _rectangle_distance(p: np.ndarray, axes: list[dict[str, Any]]) -> np.ndarray:
    """2-D distances from points (N, 2) to walls' footprints (their axis rectangles): (N, M), 0
    inside."""
    out = np.empty((len(p), len(axes)))
    for m, a in enumerate(axes):
        centre = (a['start'] + a['end']) / 2
        q = p - centre
        s, t = np.abs(q @ a['u']) - a['length'] / 2, np.abs(q @ a['across']) - a['thickness'] / 2
        out[:, m] = np.hypot(np.maximum(s, 0), np.maximum(t, 0))
    return out


def _z_overlap(a: dict[str, Any], b: dict[str, Any]) -> bool:
    shared = min(a['z1'], b['z1']) - max(a['z0'], b['z0'])
    return shared > 0.05 * min(a['z1'] - a['z0'], b['z1'] - b['z0'])


def _space_area(tris: np.ndarray) -> tuple[float, float]:
    """A space's floor area (its downward-facing triangles, seen from above) and height."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    down = n[:, 2] < 0
    norms = np.linalg.norm(n, axis=1)
    flat = down & (np.abs(n[:, 2]) > 0.9 * np.where(norms > 0, norms, 1))
    area = float(np.abs(n[flat, 2]).sum() / 2)
    v = tris.reshape(-1, 3)
    return area, float(v[:, 2].max() - v[:, 2].min())


# ------------------------------------------------------------------------------ alone ---
def model_check(model: dict[str, Any], *, clash: float = DEFAULTS['clash']) -> dict[str, Any]:
    """The model on its own."""
    elements = model['elements']
    by_type: dict[str, int] = {}
    for e in elements:
        by_type[e['type']] = by_type.get(e['type'], 0) + 1
    guids = [g for _, _, g in model['guids']]
    seen: dict[str, int] = {}
    for g in guids:
        seen[g] = seen.get(g, 0) + 1
    out: dict[str, Any] = {
        'schema': model['schema'], 'entities': model['count'], 'unit_m': model['unit'],
        'elements': len(elements), 'elements_by_type': dict(sorted(by_type.items())),
        'walls': sum(by_type.get(t, 0) for t in WALL_TYPES),
        'spaces': len(model['spaces']), 'openings': len(model['openings']),
        'storeys': [{'name': s['name'], 'elevation_m': s['elevation']}
                    for s in sorted(model['storeys'], key=lambda s: (s['elevation'] is None,
                                                                     s['elevation'] or 0))],
        'geometry_not_read': dict(sorted(model['skipped'].items())),
        'guids': len(guids),
        'malformed_guids': sum(1 for g in guids if not _GUID.match(g)),
        'duplicate_guids': sum(c - 1 for c in seen.values() if c > 1),
        'elements_without_storey': sum(1 for e in elements if not e['storey']),
    }
    voided = set(model['voids'].values())  # elements with an opening
    filled = set(model['fills'].values())  # openings with a filling
    out['openings_voiding_nothing'] = sum(1 for o in model['openings']
                                          if o['id'] not in model['voids'])
    out['fillings_without_opening'] = sum(1 for e in elements if e['type'] in FILLING_TYPES
                                          and e['id'] not in model['fills'])
    out['openings_without_filling'] = sum(1 for o in model['openings'] if o['id'] not in filled)
    out['elements_with_openings'] = len(voided)
    # Bodies: closed or not.
    hulls = [_Hull(e['triangles']) for e in elements]
    open_bodies = [e for e, h in zip(elements, hulls) if not h.body_closed]
    out['open_bodies'] = len(open_bodies)
    open_by_type: dict[str, int] = {}
    for e in open_bodies:
        open_by_type[e['type']] = open_by_type.get(e['type'], 0) + 1
    out['open_bodies_by_type'] = dict(sorted(open_by_type.items()))
    out['open_body_examples'] = [e['name'] or e['guid'] for e in open_bodies[:10]]
    # Clashes: overlaps of elements, a filling and the element its opening voids left out.
    host_of = {filler: model['voids'].get(opening) for filler, opening in model['fills'].items()}
    clashes, touching = [], 0
    for i in range(len(elements)):
        for j in range(i + 1, len(elements)):
            a, b = hulls[i], hulls[j]
            if np.any(a.lo >= b.hi) or np.any(b.lo >= a.hi):
                continue
            ei, ej = elements[i], elements[j]
            if host_of.get(ei['id']) == ej['id'] or host_of.get(ej['id']) == ei['id']:
                continue
            shared = _overlap(a, b)
            smaller = min(a.volume, b.volume)
            if shared <= 1e-9 or smaller <= 0:
                continue
            share = shared / smaller
            if share < clash:
                touching += 1
                continue
            clashes.append({'a': ei['name'] or ei['guid'], 'a_type': ei['type'],
                            'b': ej['name'] or ej['guid'], 'b_type': ej['type'],
                            'overlap_m3': shared, 'overlap_share': share})
    clashes.sort(key=lambda c: -c['overlap_share'])
    out['clash_threshold'] = clash
    out['clashes'] = len(clashes)
    out['clash_list'] = clashes[:50]
    out['joins'] = touching  # overlaps under the threshold: walls meeting at a corner
    # Spaces.
    spaces = []
    for s in model['spaces']:
        area, height = _space_area(s['triangles'])
        spaces.append({'name': s['name'], 'storey': s['storey'], 'area_m2': area,
                       'height_m': height})
    out['space_list'] = spaces
    out['space_area_m2'] = float(sum(s['area_m2'] for s in spaces))
    space_hulls = [_Hull(s['triangles']) for s in model['spaces']]
    overlapping = 0
    for i in range(len(space_hulls)):
        for j in range(i + 1, len(space_hulls)):
            a, b = space_hulls[i], space_hulls[j]
            smaller = min(a.volume, b.volume)
            if smaller > 0 and _overlap(a, b) / smaller >= clash:
                overlapping += 1
    out['overlapping_spaces'] = overlapping
    return out


# ------------------------------------------------------------------- against points ---
def against_points(model: dict[str, Any], points: np.ndarray, *,
                   tolerance: float = DEFAULTS['tolerance'], reach: float = DEFAULTS['reach'],
                   support: float = DEFAULTS['support'], spacing: float = DEFAULTS['spacing'],
                   unsupported: float = DEFAULTS['unsupported'],
                   presence: float = DEFAULTS['presence']) -> dict[str, Any]:
    """The model against the map's points.

    ``coverage`` (within ``support``) says how much of an element is where the map has it;
    ``presence`` (within the wider ``presence``) whether it is there at all. An as-built model
    drawn a few centimetres off its wall has a low coverage and a full presence; an element no
    point supports even within ``presence`` was made up.
    """
    elements = model['elements']
    if not elements:
        return {'points': int(len(points)), 'elements': 0}
    tris = np.concatenate([e['triangles'] for e in elements])
    owner = np.repeat(np.arange(len(elements)), [len(e['triangles']) for e in elements])
    index = qc.SurfaceIndex(tris, spacing=spacing)
    distance, triangle = index.query(points, reach=reach)
    near = np.isfinite(distance)
    element = np.where(near, owner[np.maximum(triangle, 0)], -1)
    from scipy.spatial import cKDTree

    tree = cKDTree(points) if len(points) else None
    rows = []
    supported_area = total_area = 0.0
    for k, e in enumerate(elements):
        d = distance[element == k]
        faces = _faces(e['triangles'])
        areas = qc.triangle_areas(e['triangles'])
        best, best_present, largest = 0.0, 0.0, float(areas[faces[0]].sum()) if faces else 0.0
        e_supported = 0.0
        for face in faces:
            face_area = float(areas[face].sum())
            samples, _, each = qc.sample_surface(e['triangles'][face], spacing)
            if not len(samples) or tree is None:
                continue
            hit, _ = tree.query(samples, distance_upper_bound=max(support, presence))
            covered = float(np.mean(hit <= support))
            e_supported += covered * face_area
            if face_area >= 0.5 * largest:
                best = max(best, covered)
                best_present = max(best_present, float(np.mean(hit <= presence)))
        supported_area += e_supported
        total_area += float(areas.sum())
        st = qc.stats(d)
        rows.append({'guid': e['guid'], 'type': e['type'], 'name': e['name'],
                     'storey': e['storey'], 'points': int(len(d)),
                     'median_m': st['median'], 'p95_m': st['p95'], 'rmse_m': st['rmse'],
                     'within_tolerance': float(np.mean(d <= tolerance)) if len(d) else None,
                     'coverage': best, 'presence': best_present,
                     'supported_area_ratio': e_supported / float(areas.sum()) if areas.sum() else None})
    by_type: dict[str, dict[str, Any]] = {}
    for r in rows:
        t = by_type.setdefault(r['type'], {'elements': 0, 'unsupported': 0, 'coverage': [],
                                           'rmse': []})
        t['elements'] += 1
        t['unsupported'] += int(r['presence'] < unsupported)
        t['coverage'].append(r['coverage'])
        if r['rmse_m'] is not None:
            t['rmse'].append(r['rmse_m'])
    for t in by_type.values():
        t['coverage_mean'] = float(np.mean(t.pop('coverage')))
        rmse = t.pop('rmse')
        t['rmse_mean_m'] = float(np.mean(rmse)) if rmse else None
    walls = [r for r in rows if r['type'] in WALL_TYPES]
    near_d = distance[near]
    return {
        'points': int(len(points)),
        'reach_m': reach, 'tolerance_m': tolerance, 'support_m': support, 'presence_m': presence,
        'explained_ratio': qc.ratio(near.sum(), len(points)),
        'within_tolerance_ratio': qc.ratio(np.sum(near_d <= tolerance), near.sum()),
        'distance_m': qc.stats(near_d),
        'supported_area_ratio': qc.ratio(supported_area, total_area),
        'unsupported_threshold': unsupported,
        'unsupported_elements': sum(1 for r in rows if r['presence'] < unsupported),
        'unsupported_walls': sum(1 for r in walls if r['presence'] < unsupported),
        'misplaced_elements': sum(1 for r in rows
                                  if r['presence'] >= unsupported and r['coverage'] < unsupported),
        'walls': {'count': len(walls),
                  'coverage_mean': float(np.mean([r['coverage'] for r in walls])) if walls else None,
                  'rmse_mean_m': (float(np.mean([r['rmse_m'] for r in walls if r['rmse_m'] is not None]))
                                  if any(r['rmse_m'] is not None for r in walls) else None)},
        'by_type': dict(sorted(by_type.items())),
        'element_list': sorted(rows, key=lambda r: (r['presence'], r['coverage'],
                                                    -(r['median_m'] or 0))),
    }


# ---------------------------------------------------------------- against reference ---
def _walls(model: dict[str, Any]) -> list[dict[str, Any]]:
    out = []
    for e in model['elements']:
        if e['type'] in WALL_TYPES:
            a = wall_axis(e['triangles'])
            if a['length'] > 0:
                a['name'] = e['name'] or e['guid']
                out.append(a)
    return out


def walls_against_reference(ours: list[dict[str, Any]], reference: list[dict[str, Any]], *,
                            taus=DEFAULTS['wall_taus'], cover: float = DEFAULTS['wall_cover'],
                            step: float = DEFAULTS['axis_step'],
                            matched: float = DEFAULTS['matched']) -> dict[str, Any]:
    """The ISPRS benchmark's wall measures: our axes' distances to the reference walls' bodies,
    the share of the reference axes ours cover, and walls found and missed."""
    taus = qc.parse_taus(taus)
    out: dict[str, Any] = {'ours': len(ours), 'reference': len(reference)}
    distances, per_ours = [], []
    for w in ours:
        p = _axis_samples(w, step)
        others = [r for r in reference if _z_overlap(w, r)]
        d = (_rectangle_distance(p, others).min(axis=1) if others else np.full(len(p), np.inf))
        distances.append(d)
        per_ours.append(float(np.mean(d <= max(taus))))
    d_all = np.concatenate(distances) if distances else np.zeros(0)
    out['distance_m'] = qc.stats(d_all)
    out['within'] = {qc.tau_key(t): qc.ratio(np.sum(d_all <= t), len(d_all)) for t in taus}
    covered_total, samples_total, per_ref = 0, 0, []
    for r in reference:
        p = _axis_samples(r, step)
        others = [w for w in ours if _z_overlap(w, r)]
        if others:
            d = _segment_distance(p, np.array([w['start'] for w in others]),
                                  np.array([w['end'] for w in others])).min(axis=1)
            hit = d <= r['thickness'] / 2 + cover
        else:
            hit = np.zeros(len(p), bool)
        covered_total += int(hit.sum())
        samples_total += len(p)
        per_ref.append(float(hit.mean()))
    out['covered_ratio'] = qc.ratio(covered_total, samples_total)
    out['cover_margin_m'] = cover
    found = sum(1 for s in per_ours if s >= matched)
    detected = sum(1 for s in per_ref if s >= matched)
    precision, recall = qc.ratio(found, len(ours)), qc.ratio(detected, len(reference))
    out['walls_matching'] = found
    out['reference_walls_found'] = detected
    out['precision'] = precision
    out['recall'] = recall
    out['fscore'] = qc.fscore(precision, recall)
    out['missed_reference_walls'] = [r['name'] for r, s in zip(reference, per_ref) if s < matched][:50]
    out['unmatched_walls'] = [w['name'] for w, s in zip(ours, per_ours) if s < matched][:50]
    return out


def against_reference(model: dict[str, Any], reference: dict[str, Any], *,
                      taus=DEFAULTS['taus'], wall_taus=DEFAULTS['wall_taus'],
                      cover: float = DEFAULTS['wall_cover'], step: float = DEFAULTS['axis_step'],
                      matched: float = DEFAULTS['matched'],
                      spacing: float = DEFAULTS['spacing']) -> dict[str, Any]:
    """The model against a reference model in the same frame."""
    from lidarslam.mesh_check import precision_recall

    taus = qc.parse_taus(taus)
    out: dict[str, Any] = {
        'walls': walls_against_reference(_walls(model), _walls(reference), taus=wall_taus,
                                         cover=cover, step=step, matched=matched)}
    # Storeys: each reference storey's elevation against the nearest of ours.
    ours_z = [s['elevation'] for s in model['storeys'] if s['elevation'] is not None]
    storeys = []
    for s in reference['storeys']:
        if s['elevation'] is None:
            continue
        nearest = min(ours_z, key=lambda z: abs(z - s['elevation'])) if ours_z else None
        storeys.append({'name': s['name'], 'reference_m': s['elevation'], 'ours_m': nearest,
                        'difference_m': None if nearest is None else nearest - s['elevation']})
    out['storeys'] = {'ours': len(model['storeys']), 'reference': len(reference['storeys']),
                      'elevations': storeys,
                      'max_abs_difference_m': max((abs(s['difference_m']) for s in storeys
                                                   if s['difference_m'] is not None), default=None)}
    ours_area = sum(_space_area(s['triangles'])[0] for s in model['spaces'])
    ref_area = sum(_space_area(s['triangles'])[0] for s in reference['spaces'])
    out['spaces'] = {'ours': len(model['spaces']), 'reference': len(reference['spaces']),
                     'area_ours_m2': ours_area, 'area_reference_m2': ref_area,
                     'area_ratio': qc.ratio(ours_area, ref_area)}
    # Surfaces: points spread over each model's elements, measured to the other's.
    if model['elements'] and reference['elements']:
        ours = np.concatenate([e['triangles'] for e in model['elements']])
        theirs = np.concatenate([e['triangles'] for e in reference['elements']])
        ours_s, _, each = qc.sample_surface(ours, spacing)
        theirs_s, _, _ = qc.sample_surface(theirs, spacing)
        accuracy, _ = qc.SurfaceIndex(theirs, spacing=spacing).query(ours_s)
        completeness, _ = qc.SurfaceIndex(ours, spacing=spacing).query(theirs_s)
        out['surfaces'] = {'accuracy_m': qc.stats(accuracy), 'completeness_m': qc.stats(completeness),
                           'at': precision_recall(accuracy, completeness, taus)}
    counts: dict[str, dict[str, int]] = {}
    for name, m in (('ours', model), ('reference', reference)):
        for e in m['elements']:
            counts.setdefault(e['type'], {'ours': 0, 'reference': 0})[name] += 1
    out['elements_by_type'] = dict(sorted(counts.items()))
    return out


def _transform_model(model: dict[str, Any], m: np.ndarray | None) -> dict[str, Any]:
    if m is None:
        return model
    for key in ('elements', 'spaces', 'openings'):
        for e in model[key]:
            e['triangles'] = qc.transform_points(m, e['triangles'].reshape(-1, 3)).reshape(-1, 3, 3)
    for s in model['storeys']:
        if s['elevation'] is not None:
            s['elevation'] = float(s['elevation'] + m[2, 3])
    return model


# --------------------------------------------------------------------------- report ---
def check(ifc_path: str | Path, *, points_path: str | Path | None = None,
          reference_path: str | Path | None = None, points_transform: np.ndarray | None = None,
          reference_transform: np.ndarray | None = None, tolerance: float = DEFAULTS['tolerance'],
          reach: float = DEFAULTS['reach'], support: float = DEFAULTS['support'],
          presence: float = DEFAULTS['presence'],
          spacing: float = DEFAULTS['spacing'], unsupported: float = DEFAULTS['unsupported'],
          clash: float = DEFAULTS['clash'], taus=DEFAULTS['taus'],
          wall_taus=DEFAULTS['wall_taus'], wall_cover: float = DEFAULTS['wall_cover'],
          voxel: float = DEFAULTS['voxel']) -> dict[str, Any]:
    """The model at ``ifc_path`` checked: the report (JSON-ready)."""
    model = read_ifc_file(ifc_path)
    report: dict[str, Any] = {
        'schema_version': 1, 'kind': 'bim',
        'inputs': {'ifc': str(ifc_path), 'points': str(points_path) if points_path else None,
                   'reference': str(reference_path) if reference_path else None},
        'settings': {'tolerance_m': tolerance, 'reach_m': reach, 'support_m': support,
                     'presence_m': presence,
                     'spacing_m': spacing, 'unsupported': unsupported, 'clash': clash,
                     'taus_m': qc.parse_taus(taus), 'wall_taus_m': qc.parse_taus(wall_taus),
                     'wall_cover_m': wall_cover, 'voxel_m': voxel},
        'model': model_check(model, clash=clash),
        'warnings': [],
    }
    m = report['model']
    if m['geometry_not_read']:
        report['warnings'].append('geometry this does not read: ' + ', '.join(
            f'{k} x{v}' for k, v in m['geometry_not_read'].items()))
    if points_path:
        points = qc.read_points(points_path)
        points = qc.voxel_downsample(qc.transform_points(points_transform, points), voxel)
        report['against_points'] = against_points(model, points, tolerance=tolerance, reach=reach,
                                                  support=support, spacing=spacing,
                                                  unsupported=unsupported, presence=presence)
        explained = report['against_points'].get('explained_ratio')
        if explained is not None and explained < 0.2:
            report['warnings'].append(
                f'only {explained:.0%} of the points lie within {reach} m of the model: are they in '
                "the model's frame? (--points-transform)")
    if reference_path:
        reference = _transform_model(read_ifc_file(reference_path), reference_transform)
        report['against_reference'] = against_reference(
            model, reference, taus=taus, wall_taus=wall_taus, cover=wall_cover, spacing=spacing)
    return qc.finite(report)


def markdown(report: dict[str, Any]) -> str:
    """The report as Markdown, to read or to paste in a pull request."""
    m = report['model']
    lines = [f"# BIM check: {Path(report['inputs']['ifc']).name}", '']
    if report.get('gate'):
        g = report['gate']
        lines += [f"**Gate {g['profile']}{' / ' + g['case'] if g['case'] else ''}: "
                  f"{'passed' if g['passed'] else 'FAILED'}** ({g['rules']} rules)", '']
        lines += [f'- {v}' for v in g['violations']] + ([''] if g['violations'] else [])
    types = ', '.join(f"{k.removeprefix('IFC').lower()} {v}" for k, v in m['elements_by_type'].items())
    storeys = ', '.join(f"{s['name']} ({qc.fmt(s['elevation_m'], ' m', 1, 2)})" for s in m['storeys'])
    lines += ['## The model on its own', '', '| | |', '|---|---|',
              f"| Schema / entities | {m['schema'] or '—'} / {m['entities']} |",
              f"| Elements | {m['elements']} ({types or 'none'}) |",
              f"| Storeys | {storeys or 'none'} |",
              f"| Spaces | {m['spaces']} ({qc.fmt(m['space_area_m2'], ' m²', 1, 1)}); overlapping: "
              f"{m['overlapping_spaces']} |",
              f"| Openings voiding nothing / without filling | {m['openings_voiding_nothing']} / "
              f"{m['openings_without_filling']} |",
              f"| Doors and windows in no opening | {m['fillings_without_opening']} |",
              f"| GlobalIds malformed / used twice | {m['malformed_guids']} / {m['duplicate_guids']} |",
              f"| Elements in no storey | {m['elements_without_storey']} |",
              f"| Bodies not closed | {m['open_bodies']}"
              + (' (' + ', '.join(f"{k.lower().removeprefix('ifc')} {v}"
                                  for k, v in m['open_bodies_by_type'].items()) + ')'
                 if m['open_bodies'] else '') + ' |',
              f"| Clashes (overlap ≥ {qc.pct(m['clash_threshold'])} of the smaller) | "
              f"{m['clashes']} (joins under it: {m['joins']}) |", '']
    for c in m['clash_list'][:10]:
        lines.append(f"- {c['a']} / {c['b']}: {qc.pct(c['overlap_share'])} "
                     f"({qc.fmt(c['overlap_m3'], ' m³', 1, 3)})")
    if m['clash_list']:
        lines.append('')
    p = report.get('against_points')
    if p and 'distance_m' in p:
        lines += ["## Against the map's points", '', '| | |', '|---|---|',
                  f"| Points within {qc.fmt(p['reach_m'], ' m', 1, 2)} of the model | "
                  f"{qc.pct(p['explained_ratio'])} |",
                  f"| Of those within {qc.cm(p['tolerance_m'])} | {qc.pct(p['within_tolerance_ratio'])} |",
                  f"| Distance median / p95 / RMSE | {qc.cm(p['distance_m']['median'])} / "
                  f"{qc.cm(p['distance_m']['p95'])} / {qc.cm(p['distance_m']['rmse'])} |",
                  f"| Surface with a point within {qc.cm(p['support_m'])} | "
                  f"{qc.pct(p['supported_area_ratio'])} |",
                  f"| Walls: coverage (mean of best faces) / RMSE | "
                  f"{qc.pct(p['walls']['coverage_mean'])} / {qc.cm(p['walls']['rmse_mean_m'])} |",
                  f"| Elements no point supports (presence within {qc.cm(p['presence_m'])} "
                  f"< {qc.pct(p['unsupported_threshold'])}) | "
                  f"{p['unsupported_elements']} (walls: {p['unsupported_walls']}) |",
                  f"| Elements there but off the map (coverage < {qc.pct(p['unsupported_threshold'])}) | "
                  f"{p['misplaced_elements']} |", '',
                  '| Element | Type | Points | Median | Coverage | Presence |', '|---|---|---|---|---|---|']
        for r in p['element_list'][:15]:
            lines.append(f"| {r['name'] or r['guid']} | {r['type'].removeprefix('IFC').lower()} | "
                         f"{r['points']} | {qc.cm(r['median_m'])} | {qc.pct(r['coverage'])} | "
                         f"{qc.pct(r['presence'])} |")
        lines.append('')
    r = report.get('against_reference')
    if r:
        w = r['walls']
        within = ', '.join(f'{k} {qc.pct(v)}' for k, v in w['within'].items())
        lines += ['## Against the reference model', '', '| | |', '|---|---|',
                  f"| Walls (ours / reference) | {w['ours']} / {w['reference']} |",
                  f"| Our walls' distance to theirs: median | {qc.cm(w['distance_m']['median'])} "
                  f"(within {within}) |",
                  f"| Reference axes covered | {qc.pct(w['covered_ratio'])} |",
                  f"| Walls precision / recall / F | {qc.pct(w['precision'])} / {qc.pct(w['recall'])} / "
                  f"{qc.pct(w['fscore'])} |",
                  f"| Storey elevations, largest difference | "
                  f"{qc.cm(r['storeys']['max_abs_difference_m'])} |",
                  f"| Spaces (ours / reference), area ratio | {r['spaces']['ours']} / "
                  f"{r['spaces']['reference']}, {qc.pct(r['spaces']['area_ratio'])} |", '']
        if r.get('surfaces'):
            lines += ['| Surfaces within | Precision | Recall | F-score |', '|---|---|---|---|']
            for row in r['surfaces']['at'].values():
                lines.append(f"| {qc.cm(row['tau_m'])} | {qc.pct(row['precision'])} | "
                             f"{qc.pct(row['recall'])} | {qc.pct(row['fscore'])} |")
            lines.append('')
    if report.get('warnings'):
        lines += ['## Warnings', ''] + [f'- {x}' for x in report['warnings']] + ['']
    return '\n'.join(lines)
