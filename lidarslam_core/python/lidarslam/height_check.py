"""Refuse an update whose height disagrees with the store before it joins the map.

A session is placed in the store by one rigid transform from its anchor, so vertical drift of
its odometry reaches the map: a lifelong NCLT session climbed 5 m above the earlier sessions
in its last 100 s (docs/roadmap/long-term-mapping-2026-11.md, "Vertical drift in the lifelong
store"). Before such a session is committed, its submap positions are compared with those of
the stored sessions where the paths overlap.

Most of that drift is a tilt of the session's anchor: registered over its first few keyframes,
roll and pitch are weakly constrained, and 0.25-1.75 degrees amount to metres at the far end.
:func:`correct` fits one rotation (roll, pitch about the first submap) and height offset to the
overlap of the whole session; on NCLT sessions the fit had not seen it brought the updates above
1.0 m (95th percentile of |dz|) from three of five to one ("Check of the tilt and height
correction on sessions the chain has not used").

A rigid correction cannot remove drift that grows inside the session (2012-03-31 climbs 5 m in
its last 100 s). :func:`profile` then lowers each submap by a height offset that is piecewise
linear in submap order, with knots every PROFILE_SPACING submaps, fitted robustly to the height
differences of the compared submaps. The corrected poses are written
as ``store_submap_poses.npy``, which take precedence over the rigid transform (lidarslam.store).

A short overlap does not fix a tilt: fitted on 20 submaps at the end of an Oxford Spires update,
it turned the session by 3.25 degrees and put it 1.5 m off where it did not overlap. Below
SHORT_OVERLAP compared submaps :func:`correct` therefore only shifts the session by minus their
median height difference (from MIN_OFFSET compared submaps) and :func:`profile` fits nothing; on
Oxford Spires chains the fit had not seen this lowered the vertical error of the three updates
it applied to from 0.127 to 0.058 m (median) and raised none (roadmap, "Only a height offset when
the overlap is short").

Paths overlap little when a session drives other streets than the store: on NCLT, update
sessions that overlapped the base path in 0-2 submaps went in uncorrected and unchecked, one
3.35 m off. :func:`ground_reference` therefore also compares the ground each submap saw with
the stored ground under it, wherever the two saw the same ground: the submap's points within
GROUND_BAND_M of the lowest in their GROUND_COLUMN_M column, each against the stored ground
point (taken the same way) within GROUND_RADIUS_M across nearest in height (a level LEVEL_GAP_M
or more away is another level), give the submap one height difference (their median, from
GROUND_MIN_POINTS). The fits and the check use these with the path differences. Against all the
stored points instead, ground a session put metres off found walls and trees at its height: on
the NCLT lifelong chain that fitted 2012-03-31 to the wrong tilt and let it in 6 m off.
"""

from __future__ import annotations

from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

from lidarslam import _core
from lidarslam.relocalization import tracked_poses

RADIUS_M = 1.5
MIN_NEIGHBOURS = 3
LEVEL_GAP_M = 2.0  # stored heights near a position further apart than this are separate levels
MIN_COMPARED = 20
SHORT_OVERLAP = 50  # below this many compared submaps: a height offset only, no tilt or profile
MIN_OFFSET = 10  # compared submaps a height offset needs
TILT_STEP_DEG = 0.25
MAX_TILT_DEG = 4.0
MIN_KEPT = 0.8  # a tilt must keep this share of the compared submaps
PROFILE_SPACING = 30  # submaps between the knots of a height profile
PROFILE_MIN = 10  # compared submaps a knot needs
PROFILE_HUBER_M = 0.3  # residuals beyond this get Huber weights in the profile fit
GROUND_COLUMN_M = 1.0  # ground: the lowest points of columns this wide
GROUND_BAND_M = 0.3  # ... and those this far above them
GROUND_RADIUS_M = 0.3  # a ground point compares with stored points this close across
GROUND_NEIGHBOURS = 64  # stored points searched per ground point
GROUND_MIN_POINTS = 50  # ground points a submap's height difference needs


def submap_poses(directories, transforms) -> list[np.ndarray]:
    """The store-frame submap poses of each session (N x 4 x 4), as export places them."""
    directories = [str(directory) for directory in directories]
    poses = [tracked_poses(directory) for directory in directories]
    matcher = _core.StoreRelocalizer(directories, [np.asarray(t, dtype=float) for t in transforms],
                                     [{}] * len(directories), poses)
    return [np.array([np.asarray(pose) for pose in session]).reshape(-1, 4, 4)
            for session in matcher.session_poses()]


def submap_positions(directories, transforms) -> list[np.ndarray]:
    """The store-frame submap positions of each session (N x 3), as export places them."""
    return [poses[:, :3, 3] for poses in submap_poses(directories, transforms)]


class HeightReference:
    """Reference submap positions indexed once in an XY grid of ``radius`` cells."""

    def __init__(self, reference: np.ndarray, radius: float = RADIUS_M,
                 min_neighbours: int = MIN_NEIGHBOURS):
        self.reference = np.asarray(reference, dtype=float).reshape(-1, 3)
        self.radius = radius
        self.min_neighbours = min_neighbours
        self.cells = defaultdict(list)
        for index, (x, y) in enumerate(np.floor(self.reference[:, :2] / radius).astype(np.int64)):
            self.cells[(x, y)].append(index)
        self.cells = {key: np.asarray(value) for key, value in self.cells.items()}

    def differences(self, update: np.ndarray, with_index: bool = False):
        """For each update position with at least ``min_neighbours`` reference positions within
        ``radius`` (XY): its height minus their median height (and, ``with_index``, the indices
        of those positions). Reference heights there that are more than LEVEL_GAP_M apart are
        separate levels; the median is that of the level (of at least ``min_neighbours``) nearest
        the position."""
        radius, reference = self.radius, self.reference
        differences, indices = [], []
        for i, position in enumerate(np.asarray(update, dtype=float).reshape(-1, 3)):
            x, y = np.floor(position[:2] / radius).astype(np.int64)
            parts = [self.cells[key] for key in ((x + dx, y + dy) for dx in (-1, 0, 1)
                                                  for dy in (-1, 0, 1)) if key in self.cells]
            if not parts:
                continue
            near = np.concatenate(parts)
            offsets = reference[near, :2] - position[:2]
            near = near[np.sum(offsets ** 2, axis=1) <= radius * radius]
            if len(near) < self.min_neighbours:
                continue
            # Where the stored paths pass under and over a place (a bridge, a gallery, a floor
            # above), their heights form levels; compare with the level nearest the position.
            heights = np.sort(reference[near, 2])
            levels = [level for level in np.split(heights, np.where(np.diff(heights) > LEVEL_GAP_M)[0] + 1)
                      if len(level) >= self.min_neighbours]
            if not levels:
                continue
            medians = np.array([float(np.median(level)) for level in levels])
            differences.append(position[2] - medians[np.argmin(np.abs(medians - position[2]))])
            indices.append(i)
        differences = np.asarray(differences, dtype=float)
        return (differences, np.asarray(indices, dtype=np.int64)) if with_index else differences


def height_differences(reference: np.ndarray, update: np.ndarray, radius: float = RADIUS_M,
                       min_neighbours: int = MIN_NEIGHBOURS) -> np.ndarray:
    """For each update position with at least ``min_neighbours`` reference positions within
    ``radius`` (XY): its height minus their median height."""
    return HeightReference(reference, radius, min_neighbours).differences(update)


class GroundReference:
    """The ground each update submap saw: one point in the submap's frame (``local``, N x 3) and
    the stored ground's height under it (``height``), for submap ``index``. Under other submap
    poses (a correction, a height profile) the point moves with its submap."""

    def __init__(self, index: np.ndarray, local: np.ndarray, height: np.ndarray):
        self.index = np.asarray(index, dtype=np.int64)
        self.local = np.asarray(local, dtype=float).reshape(-1, 3)
        self.height = np.asarray(height, dtype=float)

    def __len__(self) -> int:
        return len(self.index)

    def differences(self, poses: np.ndarray, correction: np.ndarray | None = None,
                    lowering: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
        """The height differences (and submap indices) with the submaps at ``poses`` (N x 4 x 4),
        corrected by ``correction`` (4 x 4, store frame) and lowered by ``lowering[i]``."""
        if not len(self):
            return np.zeros(0), self.index
        pose = np.asarray(poses, dtype=float)[self.index]
        xyz = np.einsum('nij,nj->ni', pose[:, :3, :3], self.local) + pose[:, :3, 3]
        if correction is not None:
            xyz = xyz @ np.asarray(correction)[:3, :3].T + np.asarray(correction)[:3, 3]
        z = xyz[:, 2]
        if lowering is not None:
            z = z - np.asarray(lowering, dtype=float)[self.index]
        return z - self.height, self.index


def ground_points(points: np.ndarray) -> np.ndarray:
    """Mask of the ``points`` within GROUND_BAND_M of the lowest in their GROUND_COLUMN_M
    column."""
    column = np.floor(points[:, :2] / GROUND_COLUMN_M).astype(np.int64)
    _, inverse = np.unique(column, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    low = np.full(inverse.max() + 1, np.inf)
    np.minimum.at(low, inverse, points[:, 2])
    return points[:, 2] < low[inverse] + GROUND_BAND_M


def ground_differences(stored: np.ndarray, update: np.ndarray, submap: np.ndarray,
                       poses: np.ndarray) -> GroundReference:
    """:class:`GroundReference` of an update session from its points (``update``, store frame,
    from submap ``submap``, placed at ``poses``) against the stored points (``stored``): ground
    against ground."""
    from scipy.spatial import cKDTree

    stored = np.asarray(stored, dtype=float).reshape(-1, 3)
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    empty = GroundReference(np.zeros(0), np.zeros((0, 3)), np.zeros(0))
    if not len(stored) or not len(update):
        return empty
    ground = ground_points(update)
    points, owner = update[ground], np.asarray(submap)[ground]
    lo, hi = points[:, :2].min(axis=0) - 1.0, points[:, :2].max(axis=0) + 1.0
    stored = stored[np.all((stored[:, :2] >= lo) & (stored[:, :2] <= hi), axis=1)]
    if len(stored):
        stored = stored[ground_points(stored)]
    if not len(stored):
        return empty
    tree = cKDTree(stored[:, :2])
    k = min(GROUND_NEIGHBOURS, len(stored))
    dz = np.full(len(points), np.nan)
    for start in range(0, len(points), 50000):
        part = points[start:start + 50000]
        distance, index = tree.query(part[:, :2], k=k, distance_upper_bound=GROUND_RADIUS_M)
        distance, index = distance.reshape(len(part), -1), index.reshape(len(part), -1)
        heights = np.where(np.isfinite(distance), stored[np.minimum(index, len(stored) - 1), 2],
                           np.inf)
        diff = part[:, 2:3] - heights
        best = diff[np.arange(len(part)), np.argmin(np.abs(diff), axis=1)]
        dz[start:start + len(part)] = np.where(np.abs(best) < LEVEL_GAP_M, best, np.nan)
    ok = np.isfinite(dz)
    points, owner, dz = points[ok], owner[ok], dz[ok]
    poses = np.asarray(poses, dtype=float)
    index, local, height = [], [], []
    order = np.argsort(owner, kind='stable')
    owners, starts = np.unique(owner[order], return_index=True)
    for k, part in zip(owners.tolist(), np.split(order, starts[1:])):
        if len(part) < GROUND_MIN_POINTS or k >= len(poses):
            continue
        centre = points[part].mean(axis=0)
        index.append(k)
        local.append(np.linalg.solve(poses[k], np.r_[centre, 1.0])[:3])
        height.append(centre[2] - float(np.median(dz[part])))
    if not index:
        return empty
    return GroundReference(np.array(index), np.array(local), np.array(height))


def ground_reference(aligned, directory: str | Path, transform) -> GroundReference | None:
    """:func:`ground_differences` of the written session in ``directory`` (store transform
    ``transform``) against the kept points of the aligned stored sessions; None when a session
    has no stored submaps to read."""
    directories = [str(path) for path, _ in aligned] + [str(directory)]
    if not hasattr(_core, 'store_points') or not all(
            (Path(path) / 'submaps.bin').is_file() for path in directories):
        return None
    transforms = [np.asarray(t, dtype=float) for _, t in aligned] + [
        np.asarray(transform, dtype=float)]
    optimized = [tracked_poses(path) for path in directories]
    stored = _core.store_points(directories[:-1], transforms=transforms[:-1],
                                optimized_poses=optimized[:-1])
    update = _core.store_points(directories[-1:], transforms=transforms[-1:],
                                optimized_poses=optimized[-1:])
    kept = (stored['state'] == 0) | (stored['state'] == 3)
    poses = submap_poses(directories[-1:], transforms[-1:])[0]
    return ground_differences(np.asarray(stored['xyz'])[kept], np.asarray(update['xyz']),
                              np.asarray(update['submap']), poses)


def _differences(index: HeightReference, update: np.ndarray, ground=None,
                 correction: np.ndarray | None = None, lowering: np.ndarray | None = None
                 ) -> tuple[np.ndarray, np.ndarray]:
    """The path height differences of ``update`` (positions) and, with ``ground`` (a
    :class:`GroundReference` and the update's submap poses), the ground ones, with their submap
    indices, ordered by submap."""
    positions = np.asarray(update, dtype=float).reshape(-1, 3)
    if correction is not None:
        positions = positions @ correction[:3, :3].T + correction[:3, 3]
    if lowering is not None:
        positions = positions - np.outer(lowering, [0.0, 0.0, 1.0])
    d, i = index.differences(positions, with_index=True)
    if ground is not None:
        reference, poses = ground
        gd, gi = reference.differences(poses, correction, lowering)
        d, i = np.r_[d, gd], np.r_[i, gi]
        order = np.argsort(i, kind='stable')
        d, i = d[order], i[order]
    return d, i


def tilt_matrix(roll: float, pitch: float, offset: float, about) -> np.ndarray:
    """The store-frame correction (4 x 4): rotate by ``roll`` and ``pitch`` (radians, one
    rotation vector about x and y) about ``about``, then lower by ``offset`` metres."""
    from scipy.spatial.transform import Rotation
    about = np.asarray(about, dtype=float)
    correction = np.eye(4)
    correction[:3, :3] = Rotation.from_rotvec([roll, pitch, 0.0]).as_matrix()
    correction[:3, 3] = about - correction[:3, :3] @ about - [0.0, 0.0, offset]
    return correction


def fit_tilt(reference: np.ndarray, update: np.ndarray, ground=None) -> dict[str, Any] | None:
    """The roll and pitch (TILT_STEP_DEG grid within MAX_TILT_DEG, about the first update
    position, keeping MIN_KEPT of the compared positions) and height offset (the median dz after
    the tilt) that minimise the 95th percentile of |dz - median dz|. None with fewer than
    MIN_COMPARED compared positions. ``ground``: a :class:`GroundReference` and the update's
    submap poses, compared too."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, _ = _differences(index, update, ground)
    if len(before) < MIN_COMPARED:
        return None
    grid = np.radians(np.arange(-MAX_TILT_DEG, MAX_TILT_DEG + 1e-9, TILT_STEP_DEG))
    best = None
    for roll in grid:
        for pitch in grid:
            tilt = tilt_matrix(roll, pitch, 0.0, update[0])
            d, _ = _differences(index, update, ground, tilt)
            if len(d) < MIN_KEPT * len(before):
                continue
            median = float(np.median(d))
            score = float(np.percentile(np.abs(d - median), 95))
            if best is None or score < best[0]:
                best = (score, float(roll), float(pitch), median)
    _, roll, pitch, offset = best
    correction = tilt_matrix(roll, pitch, offset, update[0])
    after, _ = _differences(index, update, ground, correction)
    return {'roll_deg': round(float(np.degrees(roll)), 2),
            'pitch_deg': round(float(np.degrees(pitch)), 2), 'offset_m': round(offset, 3),
            'compared_submaps': int(len(before)),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'correction': correction}


def fit_correction(reference: np.ndarray, update: np.ndarray,
                   ground=None) -> dict[str, Any] | None:
    """:func:`fit_tilt` when at least SHORT_OVERLAP update positions are compared; with
    MIN_OFFSET to SHORT_OVERLAP - 1, only a height offset (minus their median height difference;
    ``offset_only``); with fewer, None."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, _ = _differences(index, update, ground)
    if len(before) >= SHORT_OVERLAP:
        return fit_tilt(reference, update, ground)
    if len(before) < MIN_OFFSET:
        return None
    offset = float(np.median(before))
    correction = tilt_matrix(0.0, 0.0, offset, update[0])
    after, _ = _differences(index, update, ground, correction)
    return {'roll_deg': 0.0, 'pitch_deg': 0.0, 'offset_m': round(offset, 3), 'offset_only': True,
            'compared_submaps': int(len(before)),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'correction': correction}


def correct(aligned, directory: str | Path, transform) -> dict[str, Any]:
    """Fits :func:`fit_correction` for the written session in ``directory`` (store transform
    ``transform``) against the aligned stored sessions. ``store_from_session`` is the corrected
    transform (``transform`` when too few submaps overlap: ``corrected`` is then False)."""
    directories = [path for path, _ in aligned] + [str(directory)]
    poses = submap_poses(directories, [t for _, t in aligned] + [transform])
    reference = ground_reference(aligned, directory, transform)
    fit = fit_correction(np.concatenate([p[:, :3, 3] for p in poses[:-1]]), poses[-1][:, :3, 3],
                         None if reference is None else (reference, poses[-1]))
    transform = np.asarray(transform, dtype=float)
    if fit is None:
        return {'corrected': False, 'store_from_session': transform.tolist()}
    correction = fit.pop('correction')
    return {'corrected': True, **fit, 'store_from_session': (correction @ transform).tolist()}


def fit_profile(reference: np.ndarray, update: np.ndarray,
                ground=None) -> dict[str, Any] | None:
    """The height offset of each update position (see the module docstring): piecewise linear
    between knots (every PROFILE_SPACING positions, within the compared stretch) with at least
    PROFILE_MIN compared positions within PROFILE_SPACING, constant beyond the outer ones,
    fitted to the compared height differences by least squares with Huber weights
    (PROFILE_HUBER_M). None with fewer than MIN_COMPARED compared positions or no knot."""
    update = np.asarray(update, dtype=float).reshape(-1, 3)
    index = HeightReference(reference)
    before, compared = _differences(index, update, ground)
    if len(before) < MIN_COMPARED:
        return None
    # Knots stay within the compared stretch, so the offset is held, not extrapolated, beyond it.
    first, last = int(compared[0]), int(compared[-1])
    knots = sorted({int(np.clip(knot, first, last))
                    for knot in range(0, len(update) + PROFILE_SPACING - 1, PROFILE_SPACING)})
    knots = [knot for knot in knots
             if np.count_nonzero(np.abs(compared - knot) <= PROFILE_SPACING) >= PROFILE_MIN]
    if not knots:
        return None

    def basis(positions):
        return np.stack([np.interp(positions, knots, np.eye(len(knots))[k])
                         for k in range(len(knots))], axis=1)

    design = basis(compared)
    weights = np.ones(len(before))
    for _ in range(10):
        root = np.sqrt(weights)[:, None]
        values = np.linalg.lstsq(design * root, before * root[:, 0], rcond=None)[0]
        residual = np.abs(design @ values - before)
        weights = np.minimum(1.0, PROFILE_HUBER_M / np.maximum(residual, 1e-9))
    offsets = basis(np.arange(len(update))) @ values
    after, _ = _differences(index, update, ground, lowering=offsets)
    return {'knots': len(knots), 'compared_submaps': int(len(before)),
            'max_abs_offset_m': round(float(np.max(np.abs(offsets))), 3),
            'p95_abs_dz_before_m': round(float(np.percentile(np.abs(before), 95)), 3),
            'p95_abs_dz_after_m': round(float(np.percentile(np.abs(after), 95)), 3),
            'offsets': offsets}


def profile(aligned, directory: str | Path, transform) -> dict[str, Any]:
    """Fits :func:`fit_profile` for the written session in ``directory`` (store transform
    ``transform``) against the aligned stored sessions and writes the lowered submap poses to
    ``store_submap_poses.npy`` there. ``corrected`` is False (nothing written) when fewer than
    SHORT_OVERLAP submaps are compared or the fit returns None."""
    directories = [path for path, _ in aligned] + [str(directory)]
    poses = submap_poses(directories, [t for _, t in aligned] + [transform])
    reference = np.concatenate([p[:, :3, 3] for p in poses[:-1]])
    ground = ground_reference(aligned, directory, transform)
    ground = None if ground is None else (ground, poses[-1])
    compared, _ = _differences(HeightReference(reference), poses[-1][:, :3, 3], ground)
    if len(compared) < SHORT_OVERLAP:
        return {'corrected': False, 'short_overlap': True}
    fit = fit_profile(reference, poses[-1][:, :3, 3], ground)
    if fit is None:
        return {'corrected': False}
    lowered = poses[-1].copy()
    lowered[:, 2, 3] -= fit.pop('offsets')
    np.save(Path(directory) / 'store_submap_poses.npy', lowered, allow_pickle=False)
    return {'corrected': True, **fit}


def check(aligned, directory: str | Path, transform, limit: float) -> dict[str, Any]:
    """Compares the written session in ``directory`` (store transform ``transform``) with the
    aligned stored sessions. ``refused`` when at least MIN_COMPARED submaps overlap and the 95th
    percentile of their |height difference| exceeds ``limit`` metres."""
    directories = [path for path, _ in aligned] + [str(directory)]
    transforms = [t for _, t in aligned] + [transform]
    poses = submap_poses(directories, transforms)
    ground = ground_reference(aligned, directory, transform)
    reference = HeightReference(np.concatenate([p[:, :3, 3] for p in poses[:-1]]))
    differences, _ = _differences(reference, poses[-1][:, :3, 3],
                                  None if ground is None else (ground, poses[-1]))
    result: dict[str, Any] = {'compared_submaps': int(len(differences)), 'limit_m': limit,
                              'refused': False}
    if ground is not None:
        result['compared_ground_submaps'] = int(len(ground))
    if len(differences):
        result['median_dz_m'] = round(float(np.median(differences)), 3)
        result['p95_abs_dz_m'] = round(float(np.percentile(np.abs(differences), 95)), 3)
        result['refused'] = (len(differences) >= MIN_COMPARED and
                             result['p95_abs_dz_m'] > limit)
    return result
