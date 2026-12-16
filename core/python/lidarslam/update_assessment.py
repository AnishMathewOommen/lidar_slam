"""Should a session update the stored map? Where, and how much.

A session added to a long-term map store (:mod:`lidarslam.store`) changes the exported map in
two ways: its points where the earlier sessions had none, and the earlier points its change
evidence removed (``live --detect-changes``). :func:`assess` measures both, per floor cell of
the store frame (20 m by default, the cells of the map server), against the map as it was
before the session:

* ``old``: voxels (0.15 m) of the earlier sessions kept in the map before the session;
* ``new``: voxels of the session kept in the map;
* ``confirmed``: new voxels within ``match_m`` of an old one (the same surface seen again);
* ``added``: new voxels with no old one within ``match_m`` where the earlier sessions saw
  free space: their stored scans, traced from their submap origins, passed through the voxel
  from views at least 0.5 m apart and almost never hit it (the rule change evidence removes
  voxels by, run the other way). Structure the map did not have;
* ``unverified``: the other new voxels with no old one near: places the earlier sessions did
  not look into (another viewpoint, a longer range, a door open this time). They are not
  counted as changes: on real revisits most of what a session sees beyond the map is this
  (NCLT, one day apart: 74% of the session's voxels in the median cell);
* ``removed``: old voxels that were kept before the session, are removed with it, and have no
  new voxel within ``match_m``;
* ``shifted``: the other removed voxels: the session saw a surface there too, a little off (a
  wall or the ground of the two sessions a few centimetres apart, which the change evidence
  removes as seen through). Not counted as changes: on NCLT these were 40-70% of the removals
  in most pairs.

Each cell gets a decision:

* ``unseen``: the session saw too little of the cell to say anything (fewer than
  ``min_voxels`` new voxels); the map stays as it is there;
* ``new_area``: the map had almost nothing there (fewer than ``min_voxels`` old voxels);
* ``update``: the session added at least ``added_share`` of what it saw there, or removed at
  least ``removed_share`` of what the map had, and at least ``min_change_voxels`` voxels
  either way;
* ``height_off``: the session's ground there lies more than ``max_height_offset_m`` above or
  below the map's (the median over at least ``min_ground_points`` of its lowest points, each
  against the old point nearest in height within 0.3 m across). Its changes there are the
  offset, not change: a session that drifted in height sees the old ground and walls as seen
  through. It takes precedence over ``update`` and ``keep``;
* ``horizontal_off``: the session's structure there (its points more than 0.3 m above the
  lowest in their 1 m column, at least ``min_structure_points``) lies more than
  ``max_horizontal_offset_m`` off the map's across: the shift that a translation-only NDT from
  where the session was placed finds onto the map's structure (see :func:`horizontal_offsets`).
  As ``height_off``, after it;
* ``keep``: the session saw the cell and it matches the map.

and the session one recommendation:

* ``inspect``: fewer than ``min_fit_cells`` of the cells where the session overlaps the map
  have at least ``min_fit`` of what the session saw confirmed, and either fewer than
  ``min_verified_fit_cells`` have at least ``min_verified_fit`` of what it saw where the map
  looked (confirmed and added, not unverified) confirmed, or the map confirms less than
  ``min_session_verified_fit`` of what the session saw where it looked, over all those cells.
  A place that changed keeps some cells that match; a session that does not fit the map (a
  wrong anchor or height fit, or a drifted session) matches almost nowhere, and puts surfaces
  into space the map saw free in most cells.
  Its changes are not to be trusted: roll it back (``store rollback``) and look at the session.
  The second test keeps a session that sees much the map never did (leaves in summer over a
  winter map) from looking misplaced. On NCLT, sessions moved by 1 m and 3° kept 72-89% of
  their cells at 80% (the session as placed: 90-100%), but over all the cells the map confirmed
  73-87% of what they saw where it looked, against 92-99% placed. Also ``inspect`` when at
  least ``max_height_off_cells`` of the cells with ground in both are ``height_off`` (the live
  height check compares only where the paths overlap, within 1.5 m, and does not run below 20
  such submaps), or at least ``max_horizontal_off_cells`` of the cells with structure in both
  are off across by more than ``inspect_horizontal_offset_m``: a session that drifted a metre
  across still has most of what it saw within ``match_m`` of the map's surfaces in dense
  surroundings, so the fits above pass it. A metre, not the cells' half: the sessions of a long-term
  store disagree among themselves by 0.3-0.5 m, and on NCLT's 20-session store a third to
  half of the cells of most sessions were off by more than 0.5 m against the ground truth;
* ``keep``: no new area and fewer than ``min_update_cells`` of the cells it saw changed (a
  parked car, a door): the map is current, the session changes nothing
  worth a new map version (``store rollback`` keeps the map as it was);
* ``update``: at least ``min_update_cells`` of the cells the session saw changed, or some
  are new: review them (``store candidates``,
  ``store review-pack``), export, and check the exported map for localization again;
* ``remap``: more than ``remap_share`` of the cells the session saw changed: the place changed
  more than an update covers well; map it again from scratch.

Without change evidence (a session added without ``--detect-changes``) ``removed`` is 0 and
the decisions rest on what the session added alone; the summary says so. :func:`assess_points`
without ``seen_free`` counts every unmatched new voxel as added (no visibility check).

Checked on six NCLT pairs, 1 day to 10 months apart (docs/long-term-maps.md): the sessions with
small height errors against the ground truth are ``update``, those with large ones
``inspect``, and every one moved by 1 m and 3 degrees is ``inspect``. Once their heights were
fitted to the ground, the two updates more than a metre off across (at the median against the
ground truth) were off by more than 0.5 m in 30-38% of their cells, the other four in 0-20%.
NCLT has no labels of what changed, so the cell decisions say where to look, not how much changed.
"""

from __future__ import annotations

import csv
import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from lidarslam import _core
from lidarslam.map_edits import KEPT, KEPT_BY_EDIT, VOXEL_M, _keys

DECISIONS = ('keep', 'update', 'new_area', 'height_off', 'horizontal_off', 'unseen')
RECOMMENDATIONS = ('keep', 'update', 'remap', 'inspect')

DEFAULTS = {
    'cell_m': 20.0,
    'match_m': 0.3,
    'min_voxels': 200,
    'min_change_voxels': 50,
    'added_share': 0.10,
    'removed_share': 0.10,
    'min_fit': 0.5,
    'min_fit_cells': 0.25,
    'min_verified_fit': 0.8,
    'min_verified_fit_cells': 0.8,
    'min_session_verified_fit': 0.9,
    'remap_share': 0.5,
    'min_update_cells': 0.05,
    'max_height_offset_m': 0.3,
    'min_ground_points': 200,
    'max_height_off_cells': 0.25,
    'max_horizontal_offset_m': 0.5,
    'inspect_horizontal_offset_m': 1.0,
    'min_structure_points': 200,
    'max_horizontal_off_cells': 0.3,
}


def _kept_voxels(points: dict[str, np.ndarray], select: np.ndarray) -> np.ndarray:
    """Unique voxels (N x 3, int64) of the kept points among ``select``."""
    state = points['state']
    kept = select & ((state == KEPT) | (state == KEPT_BY_EDIT))
    voxels = np.asarray(points['voxel'], dtype=np.int64)[kept]
    if voxels.size == 0:
        return np.zeros((0, 3), dtype=np.int64)
    return np.unique(voxels, axis=0)


def _store_points(store: Any, sessions: list[dict[str, Any]]) -> dict[str, np.ndarray]:
    dirs, extra = store._session_args(sessions)
    return _core.store_points(dirs, **extra)


def voxel_changes(before: dict[str, np.ndarray], after: dict[str, np.ndarray], target: int,
                  match_m: float = DEFAULTS['match_m'],
                  seen_free: Callable[[np.ndarray], np.ndarray] | None = None
                  ) -> dict[str, np.ndarray]:
    """The old, new, confirmed, added, unverified, removed and shifted voxels (each N x 3) of
    session ``target``, from the store points before it (sessions ``0 .. target - 1``) and with
    it (``0 .. target``). ``seen_free(voxels)`` says which of the unmatched new voxels the
    earlier sessions saw free (those are added, the others unverified); without it all are
    added. Removed voxels with a new voxel within ``match_m`` are shifted, not removed."""
    from scipy.spatial import cKDTree

    old = _kept_voxels(before, before['session'] < target)
    old_after = _kept_voxels(after, after['session'] < target)
    new = _kept_voxels(after, after['session'] == target)
    if old.size and old_after.size:
        removed = old[~np.isin(_keys(old), _keys(old_after))]
    else:
        removed = old
    if old.size and new.size:
        distance, _ = cKDTree(old * VOXEL_M).query(
            new * VOXEL_M, distance_upper_bound=match_m + 1e-9)
        near = np.isfinite(distance)
    else:
        near = np.zeros(len(new), dtype=bool)
    unmatched = new[~near]
    free = (np.asarray(seen_free(unmatched), dtype=bool) if seen_free is not None and
            unmatched.size else np.ones(len(unmatched), dtype=bool))
    if removed.size and new.size:
        distance, _ = cKDTree(new * VOXEL_M).query(
            removed * VOXEL_M, distance_upper_bound=match_m + 1e-9)
        replaced = np.isfinite(distance)
    else:
        replaced = np.zeros(len(removed), dtype=bool)
    return {'old': old, 'new': new, 'confirmed': new[near], 'added': unmatched[free],
            'unverified': unmatched[~free], 'removed': removed[~replaced],
            'shifted': removed[replaced]}


def seen_free_by(store: Any, sessions: list[dict[str, Any]], target: int,
                 before: dict[str, np.ndarray]) -> Callable[[np.ndarray], np.ndarray]:
    """``seen_free`` for :func:`voxel_changes`: change evidence over session ``target``'s stored
    voxels, observed by the earlier sessions' kept points (``before``) from their submap origins.
    A voxel is seen free by the rule that removes voxels (``live --detect-changes``)."""
    from scipy.spatial import cKDTree

    from lidarslam.relocalization import tracked_poses

    dirs, transforms = zip(*store._aligned_sessions()[:target + 1])
    poses = _core.StoreRelocalizer(list(dirs), list(transforms), [{}] * len(dirs),
                                   [tracked_poses(d) for d in dirs]).session_poses()
    evidence = _core.MapChangeEvidence([dirs[target]], [poses[target]])
    state = before['state']
    kept = (before['session'] < target) & ((state == KEPT) | (state == KEPT_BY_EDIT))
    owners = np.stack([before['session'][kept], before['submap'][kept]], axis=1)
    xyz = np.asarray(before['xyz'])[kept]
    order = np.lexsort((owners[:, 1], owners[:, 0]))
    owners, xyz = owners[order], xyz[order]
    starts = np.flatnonzero(np.r_[True, np.any(owners[1:] != owners[:-1], axis=1)])
    for start, stop in zip(starts, np.r_[starts[1:], len(owners)]):
        session, submap = owners[start]
        origin = np.asarray(poses[session][submap])[:3, 3]
        evidence.observe(origin, np.ascontiguousarray(xyz[start:stop], dtype='f4'))
    rows = evidence.rows()
    # session, submap, local voxel xyz, hits, misses, separated views, decision (2: removed)
    free = rows[rows[:, 8] == 2]
    if not len(free):
        return lambda voxels: np.zeros(len(voxels), dtype=bool)
    target_poses = np.asarray(poses[target])[free[:, 1]]
    local = (free[:, 2:5] + 0.5) * VOXEL_M
    centers = np.einsum('nij,nj->ni', target_poses[:, :3, :3], local) + target_poses[:, :3, 3]
    tree = cKDTree(centers)

    def seen_free(voxels: np.ndarray) -> np.ndarray:
        distance, _ = tree.query((voxels + 0.5) * VOXEL_M, distance_upper_bound=VOXEL_M)
        return np.isfinite(distance)
    return seen_free


def _cell_counts(voxels: dict[str, np.ndarray], cell_m: float) -> dict[tuple[int, int], dict]:
    cells: dict[tuple[int, int], dict[str, int]] = {}
    for kind, v in voxels.items():
        if not v.size:
            continue
        xy = np.floor((v[:, :2] + 0.5) * VOXEL_M / cell_m).astype(np.int64)
        keys, counts = np.unique(xy, axis=0, return_counts=True)
        for (cx, cy), count in zip(keys.tolist(), counts.tolist()):
            cells.setdefault((cx, cy), dict.fromkeys(voxels, 0))[kind] = int(count)
    return cells


def height_offsets(before: dict[str, np.ndarray], after: dict[str, np.ndarray], target: int,
                   cell_m: float) -> dict[tuple[int, int], tuple[float, int]]:
    """Per cell: the median height of session ``target``'s ground above the map's before it, and
    how many ground points it rests on. Ground: the session's points within 0.3 m of the lowest
    in their 1 m column; each against the old point within 0.3 m across nearest in height (a
    difference of 2 m or more is another level, not an offset)."""
    from scipy.spatial import cKDTree

    def kept(points: dict[str, np.ndarray], select: np.ndarray) -> np.ndarray:
        state = points['state']
        return np.asarray(points['xyz'], dtype=np.float64)[
            select & ((state == KEPT) | (state == KEPT_BY_EDIT))]

    old = kept(before, before['session'] < target)
    new = kept(after, after['session'] == target)
    if not len(old) or not len(new):
        return {}
    column = np.floor(new[:, :2]).astype(np.int64)
    _, inverse = np.unique(column, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    low = np.full(inverse.max() + 1, np.inf)
    np.minimum.at(low, inverse, new[:, 2])
    ground = new[new[:, 2] < low[inverse] + 0.3]
    distance, index = cKDTree(old[:, :2]).query(ground[:, :2], k=min(64, len(old)),
                                                distance_upper_bound=0.3)
    distance, index = distance.reshape(len(ground), -1), index.reshape(len(ground), -1)
    heights = np.where(np.isfinite(distance), old[np.minimum(index, len(old) - 1), 2], np.inf)
    diff = ground[:, 2:3] - heights
    dz = diff[np.arange(len(ground)), np.argmin(np.abs(diff), axis=1)]
    ok = np.abs(dz) < 2.0
    if not ok.any():
        return {}
    cells = np.floor(ground[ok, :2] / cell_m).astype(np.int64)
    keys, inverse = np.unique(cells, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    order = np.argsort(inverse, kind='stable')
    parts = np.split(dz[ok][order], np.cumsum(np.bincount(inverse))[:-1])
    return {(int(cx), int(cy)): (float(np.median(part)), len(part))
            for (cx, cy), part in zip(keys.tolist(), parts)}


class _StructureCells:
    """The old structure as normal distributions in cubes of ``size`` m: per cube with at
    least 5 points, the mean and the inverse covariance of the points' xy, regularised (each
    variance at least 1% of the largest and (0.05 ``size``)^2)."""

    def __init__(self, xyz: np.ndarray, size: float):
        self.size = size
        keys, inverse, counts = np.unique(self._keys(xyz), return_inverse=True,
                                          return_counts=True)
        inverse = inverse.ravel()
        xy = xyz[:, :2]
        sums = np.zeros((len(keys), 2))
        np.add.at(sums, inverse, xy)
        mean = sums / counts[:, None]
        d = xy - mean[inverse]
        cov = np.zeros((len(keys), 2, 2))
        np.add.at(cov, inverse, d[:, :, None] * d[:, None, :])
        cov /= np.maximum(counts - 1, 1)[:, None, None]
        w, v = np.linalg.eigh(cov)
        w = np.maximum(w, np.maximum(w[:, 1:2] * 0.01, (0.05 * size) ** 2))
        icov = np.einsum('nij,nj,nkj->nik', v, 1.0 / w, v)
        dense = counts >= 5
        self.keys, self.mean, self.icov = keys[dense], mean[dense], icov[dense]

    def _keys(self, xyz: np.ndarray, dx: int = 0, dy: int = 0) -> np.ndarray:
        k = np.floor(xyz / self.size).astype(np.int64) + (1 << 20)
        return ((k[:, 0] + dx) << 42) | ((k[:, 1] + dy) << 21) | k[:, 2]

    def _match(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Per point: the closest (Mahalanobis) of its cube and the eight around it across, and
        the squared distance to it (inf where none holds a distribution)."""
        best = np.full(len(points), np.inf)
        index = np.zeros(len(points), dtype=np.int64)
        if not len(self.keys):
            return index, best
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                keys = self._keys(points, dx, dy)
                found = np.searchsorted(self.keys, keys).clip(0, len(self.keys) - 1)
                hit = self.keys[found] == keys
                r = points[hit, :2] - self.mean[found[hit]]
                d = np.einsum('ni,nij,nj->n', r, self.icov[found[hit]], r)
                closer = np.zeros(len(points), dtype=bool)
                closer[hit] = d < best[hit]
                best[closer] = d[closer[hit]]
                index[closer] = found[closer]
        return index, best

    def step(self, points: np.ndarray) -> tuple[np.ndarray, int] | None:
        """The Gauss-Newton step of the shift (xy), each point against its closest distribution
        (_match), and how many points had one."""
        index, best = self._match(points)
        inside = np.isfinite(best)
        if not inside.any():
            return None
        icov = self.icov[index[inside]]
        residual = points[inside, :2] - self.mean[index[inside]]
        hessian = icov.sum(axis=0)
        gradient = np.einsum('nij,nj->i', icov, residual)
        return -np.linalg.solve(hessian, gradient), int(inside.sum())

    def fitting(self, points: np.ndarray) -> float:
        """The share of the points within 3 standard deviations of their closest distribution."""
        return float(np.mean(self._match(points)[1] < 9.0))


def horizontal_offsets(before: dict[str, np.ndarray], after: dict[str, np.ndarray],
                       target: int, cell_m: float, sample: int = 3000
                       ) -> dict[tuple[int, int], tuple[float, float, int]]:
    """Per cell: the horizontal shift (x, y) that brings session ``target``'s structure onto the
    map's before it, and how many structure points it rests on. Structure: one point per voxel,
    more than 0.3 m above the lowest in its 1 m column (ground pins nothing across). The shift is
    a translation-only NDT from zero (up to ``sample`` points of the cell, against the old
    structure as normal distributions in 2 m and then 1 m cubes, each point against the closest
    of its cube and the eight around it, six Gauss-Newton steps each):
    it aligns to where the old surfaces lie on average, which a nearest-point match does not
    find once several sessions have thickened them, and reaches a few metres. A cell is left
    out where the shift brings fewer than half its points onto the old surfaces, or fewer than
    where the session was placed."""

    def structure(points: dict[str, np.ndarray], select: np.ndarray) -> np.ndarray:
        state = points['state']
        keep = select & ((state == KEPT) | (state == KEPT_BY_EDIT))
        if not keep.any():
            return np.zeros((0, 3))
        xyz = np.asarray(points['xyz'], dtype=np.float64)[keep]
        _, first = np.unique(np.asarray(points['voxel'], dtype=np.int64)[keep], axis=0,
                             return_index=True)
        xyz = xyz[first]
        _, inverse = np.unique(np.floor(xyz[:, :2]).astype(np.int64), axis=0,
                               return_inverse=True)
        inverse = inverse.ravel()
        low = np.full(inverse.max() + 1, np.inf)
        np.minimum.at(low, inverse, xyz[:, 2])
        return xyz[xyz[:, 2] > low[inverse] + 0.3]

    old = structure(before, before['session'] < target)
    new = structure(after, after['session'] == target)
    if len(old) < 100 or not len(new):
        return {}
    scales = [_StructureCells(old, size) for size in (2.0, 1.0)]
    rng = np.random.default_rng(0)
    cells = np.floor(new[:, :2] / cell_m).astype(np.int64)
    keys, inverse = np.unique(cells, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    order = np.argsort(inverse, kind='stable')
    offsets = {}
    for (cx, cy), part in zip(keys.tolist(),
                              np.split(order, np.cumsum(np.bincount(inverse))[:-1])):
        points = new[part]
        if len(points) > sample:
            points = points[rng.choice(len(points), sample, replace=False)]
        shift = np.zeros(3)
        settled = True
        for scale in scales:
            for _ in range(6):
                result = scale.step(points + shift)
                if result is None or result[1] < 100:
                    settled = False
                    break
                shift[:2] += result[0]
                if np.hypot(*result[0]) < 1e-3:
                    break
            if not settled:
                break
        # A shift is kept only where it brings at least half the points onto the old surfaces
        # (1 m distributions) and no fewer than where the session was placed: elsewhere the
        # NDT ran off into structure that does not match (sparse, far from the trajectory).
        if settled:
            fitting = scales[-1].fitting(points + shift)
            settled = fitting >= 0.5 and fitting >= scales[-1].fitting(points)
        if settled:
            offsets[(int(cx), int(cy))] = (float(shift[0]), float(shift[1]), len(part))
    return offsets


def judge_cell(counts: dict[str, int], params: dict[str, Any]) -> dict[str, Any]:
    """The decision for one cell from its voxel counts (see the module docstring)."""
    old, new = counts['old'], counts['new']
    added, removed, confirmed = counts['added'], counts['removed'], counts['confirmed']
    added_share = added / new if new else 0.0
    removed_share = removed / old if old else 0.0
    fit = confirmed / new if new else float('nan')
    looked = confirmed + added
    verified_fit = confirmed / looked if looked else float('nan')
    ground_points = counts.get('ground_points', 0)
    if new < params['min_voxels'] and removed < params['min_change_voxels']:
        decision = 'unseen'
    elif old < params['min_voxels']:
        decision = 'new_area'
    elif (ground_points >= params['min_ground_points'] and
          abs(counts['height_offset_m']) > params['max_height_offset_m']):
        decision = 'height_off'
    elif _horizontally_off(counts, params):
        decision = 'horizontal_off'
    elif ((added_share >= params['added_share'] and added >= params['min_change_voxels']) or
          (removed_share >= params['removed_share'] and
           removed >= params['min_change_voxels'])):
        decision = 'update'
    else:
        decision = 'keep'
    return {'decision': decision, 'added_share': added_share, 'removed_share': removed_share,
            'fit': fit, 'verified_fit': verified_fit}


def _horizontally_off(cell: dict[str, Any], params: dict[str, Any],
                      limit: str = 'max_horizontal_offset_m') -> bool:
    return (cell.get('structure_points', 0) >= params['min_structure_points'] and
            float(np.hypot(cell['horizontal_offset_x_m'], cell['horizontal_offset_y_m']))
            > params[limit])


def recommend(cells: list[dict[str, Any]], params: dict[str, Any]) -> tuple[str, list[str]]:
    """The recommendation for the session and the reasons for it."""
    seen = [c for c in cells if c['decision'] != 'unseen']
    overlap = [c for c in seen if c['decision'] != 'new_area']
    reasons = []
    if overlap:
        fitting = sum(c['fit'] >= params['min_fit'] for c in overlap) / len(overlap)
        verified = sum(c['verified_fit'] >= params['min_verified_fit']
                       for c in overlap) / len(overlap)
        confirmed = sum(c['confirmed'] for c in overlap)
        looked = confirmed + sum(c['added'] for c in overlap)
        overall = confirmed / looked if looked else 1.0
        if fitting < params['min_fit_cells'] and (
                verified < params['min_verified_fit_cells']
                or overall < params['min_session_verified_fit']):
            reasons.append(
                f'{fitting:.0%} of the {len(overlap)} cells where the session overlaps the map '
                f'confirm at least {params["min_fit"]:.0%} of what it saw (fewer than '
                f'{params["min_fit_cells"]:.0%}), {verified:.0%} confirm at least '
                f'{params["min_verified_fit"]:.0%} of what it saw where the map looked (at '
                f'least {params["min_verified_fit_cells"]:.0%} fit), and over them the map '
                f'confirms {overall:.0%} of it (at least '
                f'{params["min_session_verified_fit"]:.0%} fits): the session does not fit the '
                'map, so its changes are not to be trusted')
            return 'inspect', reasons
    if not seen:
        reasons.append('the session saw no cell of the map well enough to judge it')
        return 'keep', reasons
    grounded = [c for c in overlap if c.get('ground_points', 0) >= params['min_ground_points']]
    off = sum(c['decision'] == 'height_off' for c in grounded)
    if grounded and off >= params['max_height_off_cells'] * len(grounded):
        reasons.append(
            f'in {off} of the {len(grounded)} cells with ground in both, the session\'s ground '
            f'lies more than {params["max_height_offset_m"]:g} m above or below the map\'s (at '
            f'least {params["max_height_off_cells"]:.0%}): the session drifted in height, so '
            'its changes are not to be trusted')
        return 'inspect', reasons
    structured = [c for c in overlap
                  if c.get('structure_points', 0) >= params['min_structure_points']]
    across = sum(_horizontally_off(c, params, 'inspect_horizontal_offset_m') for c in structured)
    if structured and across >= params['max_horizontal_off_cells'] * len(structured):
        reasons.append(
            f'in {across} of the {len(structured)} cells with structure in both, the session\'s '
            f'structure lies more than {params["inspect_horizontal_offset_m"]:g} m off the map\'s '
            f'across (at least {params["max_horizontal_off_cells"]:.0%}): the session drifted '
            'or was placed off, so its changes are not to be trusted')
        return 'inspect', reasons
    updated = sum(c['decision'] == 'update' for c in seen)
    new_areas = sum(c['decision'] == 'new_area' for c in seen)
    if not new_areas and updated < params['min_update_cells'] * len(seen):
        if updated:
            reasons.append(f'{updated} of the {len(seen)} cells the session saw changed (fewer '
                           f'than {params["min_update_cells"]:.0%}): small changes, listed '
                           'below; the rest match the map')
        else:
            reasons.append(f'all {len(seen)} cells the session saw match the map')
        return 'keep', reasons
    share = (updated + new_areas) / len(seen)
    reasons.append(f'{updated} of the {len(seen)} cells the session saw changed and '
                   f'{new_areas} are new')
    if share > params['remap_share'] and updated > new_areas:
        reasons.append(f'{share:.0%} of the cells it saw changed (above '
                       f'{params["remap_share"]:.0%}): map the place again')
        return 'remap', reasons
    return 'update', reasons


def assess(store: Any, session_id: str | None = None,
           params: dict[str, Any] | None = None) -> dict[str, Any]:
    """Assess a committed session (the latest by default) against the sessions before it."""
    params = {**DEFAULTS, **(params or {})}
    sessions = store.sessions
    ids = [entry['id'] for entry in sessions]
    session_id = session_id or (ids[-1] if ids else None)
    if session_id not in ids:
        raise ValueError(f'session {session_id} is not committed in the store')
    target = ids.index(session_id)
    if target == 0:
        raise ValueError('the first session of a store has nothing to update')
    if len(store._aligned_sessions()) < target + 1 or any(
            'store_from_session' not in sessions[i] for i in range(1, target + 1)):
        raise ValueError('the session or one before it is not in the store frame (not anchored)')
    before = _store_points(store, sessions[:target])
    after = _store_points(store, sessions[:target + 1])
    seen_free = (seen_free_by(store, sessions, target, before)
                 if hasattr(_core, 'StoreRelocalizer') else None)
    return assess_points(before, after, target, sessions[target], params, seen_free)


def assess_points(before: dict[str, np.ndarray], after: dict[str, np.ndarray], target: int,
                  entry: dict[str, Any], params: dict[str, Any] | None = None,
                  seen_free: Callable[[np.ndarray], np.ndarray] | None = None
                  ) -> dict[str, Any]:
    """:func:`assess` on store points already read (``store.points`` dictionaries)."""
    params = {**DEFAULTS, **(params or {})}
    voxels = voxel_changes(before, after, target, params['match_m'], seen_free)
    heights = height_offsets(before, after, target, params['cell_m'])
    across = horizontal_offsets(before, after, target, params['cell_m'])
    cells = []
    for (cx, cy), counts in sorted(_cell_counts(voxels, params['cell_m']).items()):
        cell = {'cell_x': cx, 'cell_y': cy,
                'x_min': cx * params['cell_m'], 'y_min': cy * params['cell_m'], **counts}
        offset, ground_points = heights.get((cx, cy), (float('nan'), 0))
        cell.update(height_offset_m=offset, ground_points=ground_points)
        dx, dy, structure_points = across.get((cx, cy), (float('nan'), float('nan'), 0))
        cell.update(horizontal_offset_x_m=dx, horizontal_offset_y_m=dy,
                    structure_points=structure_points)
        cell.update(judge_cell(cell, params))
        cells.append(cell)
    recommendation, reasons = recommend(cells, params)
    notes = []
    if seen_free is None:
        notes.append('Added voxels were not checked against what the earlier sessions saw: '
                      'new viewpoints count as changes.')
    if not entry.get('map_change_evidence'):
        notes.append('The session has no change evidence (it was added without '
                     '--detect-changes): removals were not assessed.')
    totals = {kind: int(len(v)) for kind, v in voxels.items()}
    decisions = {d: sum(c['decision'] == d for c in cells) for d in DECISIONS}
    return {
        'session': entry['id'],
        'recommendation': recommendation,
        'reasons': reasons,
        'notes': notes,
        'voxels': totals,
        'cells': decisions,
        'changed_cells': [c for c in cells
                          if c['decision'] in ('update', 'new_area', 'height_off',
                                               'horizontal_off')],
        'all_cells': cells,
        'params': params,
    }


NEXT_STEPS = {
    'keep': 'The map is current here. Keep the session if you want its history, or take it '
            'off the map to keep the map version unchanged: `python -m lidarslam store '
            'rollback STORE`.',
    'update': 'Review what changed (`python -m lidarslam store candidates STORE`, or the map '
              'editor with `store review-pack`), export the map (`store export`), and check the '
              'new map for localization again before using it.',
    'remap': 'Most of what the session saw changed. Map the place again as a new store '
             'rather than updating this one, then check the new map for localization.',
    'inspect': 'Take the session off the map (`python -m lidarslam store rollback STORE`) and '
               'look at its anchor and height fit (session.json) before adding it again. A '
               'session that drifted in height where its path does not overlap the stored ones '
               'is not corrected by the height fits: start it where it overlaps them longer.',
}


def write(summary: dict[str, Any], out_dir: str | Path) -> Path:
    """summary.json, cells.csv and report.md in ``out_dir``; returns the report's path."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'summary.json').write_text(
        json.dumps({k: v for k, v in summary.items() if k != 'all_cells'}, indent=2) + '\n',
        encoding='utf-8')
    fields = ['cell_x', 'cell_y', 'x_min', 'y_min', 'decision', 'old', 'new', 'confirmed',
              'added', 'unverified', 'removed', 'shifted', 'added_share', 'removed_share', 'fit',
              'verified_fit', 'height_offset_m', 'ground_points', 'horizontal_offset_x_m',
              'horizontal_offset_y_m', 'structure_points']
    with (out / 'cells.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(summary['all_cells'])
    cell_m = summary['params']['cell_m']
    v, c = summary['voxels'], summary['cells']
    lines = [
        f'# Map update check: session {summary["session"]}: {summary["recommendation"].upper()}',
        '',
        *[f'- {reason}' for reason in summary['reasons']],
        '',
        NEXT_STEPS[summary['recommendation']],
        '',
        *[f'> {note}\n' for note in summary['notes']],
        f'Voxels ({VOXEL_M} m): {v["old"]} in the map before, {v["new"]} from the session, '
        f'{v["confirmed"]} confirmed, {v["added"]} added, {v["unverified"]} not seen before '
        f'(not counted), {v["removed"]} removed, {v["shifted"]} removed but seen again nearby '
        f'(shifted, not counted).',
        '',
        f'Cells ({cell_m:g} m): ' + ', '.join(f'{c[d]} {d}' for d in DECISIONS) + '.',
        '',
    ]
    if summary['changed_cells']:
        lines += ['## Cells to update', '',
                  '| Cell (x, y) m | Decision | Added | Removed | Fit | Ground height | Across |',
                  '|---|---|---|---|---|---|---|']
        for cell in summary['changed_cells']:
            fit = '' if np.isnan(cell['fit']) else f'{cell["fit"]:.0%}'
            height = (f'{cell["height_offset_m"]:+.2f} m'
                      if cell.get('ground_points', 0) >= summary['params']['min_ground_points']
                      else '')
            shift = np.hypot(cell['horizontal_offset_x_m'], cell['horizontal_offset_y_m'])
            structured = cell.get('structure_points', 0) >= summary['params'][
                'min_structure_points']
            across = f'{shift:.2f} m' if structured else ''
            lines.append(
                f'| {cell["x_min"]:g}..{cell["x_min"] + cell_m:g}, '
                f'{cell["y_min"]:g}..{cell["y_min"] + cell_m:g} | {cell["decision"]} | '
                f'{cell["added"]} ({cell["added_share"]:.0%}) | '
                f'{cell["removed"]} ({cell["removed_share"]:.0%}) | {fit} | {height} '
                f'| {across} |')
        lines.append('')
    report = out / 'report.md'
    report.write_text('\n'.join(lines), encoding='utf-8')
    return report
