"""Bend each session onto the store before it joins: a 3D translation profile (preregistered,
roadmap "A 3D translation profile at commit, against ground truth").

  profile3d_eval.py STORE BENCH POINTS_DIR OUT.json

The height profile fits one height offset every 30 submaps along a session from submap heights.
This fits a 3D translation every KNOT_SUBMAPS submaps from the session's surface points against
the store's: for each knot, the points of the submaps within KNOT_SUBMAPS of it are moved onto the
surfaces of the sessions committed before (point-to-plane, translation only, Huber HUBER_M,
minimum-norm along directions the surfaces do not fix); the translation is linear between knots
and held beyond the outer ones. It is applied offline, in the chain's order, to store E's
committed placement (each session against the corrected sessions before it), and every session
is then scored against NCLT ground truth as in store_ape.py (one store-to-truth transform for all
twenty). POINTS_DIR holds each session's points with their submap index (<id>.npz).
"""

import json
from pathlib import Path
import sys

import numpy as np

KNOT_SUBMAPS = 30
HUBER_M = 0.03
ITERATIONS = 15
LEAF_M = 0.2
REACH_M = 1.0


def fit_translation(points, target, normals, tree):
    """Translation t moving ``points`` onto the target surfaces (point-to-plane, Huber)."""
    t = np.zeros(3)
    for _ in range(ITERATIONS):
        distance, index = tree.query(points + t, distance_upper_bound=REACH_M)
        found = np.isfinite(distance)
        if found.sum() < 200:
            return None
        n = normals[index[found]]
        residual = np.einsum('ij,ij->i', points[found] + t - target[index[found]], n)
        weights = np.minimum(1.0, HUBER_M / np.maximum(np.abs(residual), 1e-9))
        root = np.sqrt(weights)[:, None]
        step = np.linalg.lstsq(n * root, -residual * root[:, 0], rcond=0.1)[0]
        t = t + step
        if np.linalg.norm(step) < 1e-4:
            break
    return t


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from scipy.spatial import cKDTree
    from lidarslam import displacement as d
    from store_ape import DAYS, RUNS, umeyama  # noqa: F401
    import store_ape

    store_dir, bench, points_dir, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
    from lidarslam.store import Store
    store = Store.open(store_dir)
    ids = [e['id'] for e in store.sessions]
    shifts = {ids[0]: None}
    reference = []
    report = {'sessions': []}
    for k, sid in enumerate(ids):
        data = np.load(points_dir / f'{sid}.npz')
        xyz, submap = data['xyz'].astype(np.float64), data['submap']
        count = int(submap.max()) + 1
        if k > 0:
            target = d._voxel(np.concatenate(reference), LEAF_M)
            normals, curvature = d._batched_normals(target)
            keep = curvature <= d.MAX_CURVATURE
            target, normals = target[keep], normals[keep]
            tree = cKDTree(target)
            knots, values = [], []
            for knot in range(0, count, KNOT_SUBMAPS):
                window = np.abs(submap.astype(np.int64) - knot) <= KNOT_SUBMAPS
                local = d._voxel(xyz[window], LEAF_M) if window.any() else np.zeros((0, 3))
                if len(local) < 500:
                    continue
                _, local_curvature = d._batched_normals(local)
                t = fit_translation(local[local_curvature <= d.MAX_CURVATURE], target, normals, tree)
                if t is not None:
                    knots.append(knot)
                    values.append(t)
            if knots:
                values = np.array(values)
                per_submap = np.stack([np.interp(np.arange(count), knots, values[:, c])
                                       for c in range(3)], 1)
            else:
                per_submap = np.zeros((count, 3))
            shifts[sid] = per_submap
            xyz = xyz + per_submap[submap]
            report['sessions'].append({'session': sid, 'knots': len(knots),
                                       'shift_m_p50_p95': [round(float(v), 4) for v in np.percentile(
                                           np.linalg.norm(per_submap, axis=1), [50, 95])]})
            print(report['sessions'][-1], flush=True)
        reference.append(d._voxel(xyz, LEAF_M))
    np.savez(out.replace('.json', '_shifts.npz'), **{k: v for k, v in shifts.items() if v is not None})
    # Score: store_ape's computation with the submap positions shifted.
    store_ape.SHIFTS = shifts
    sys.argv = ['store_ape', store_dir, str(bench), out.replace('.json', '_ape.json')]
    store_ape.main()
    report['ape'] = json.load(open(out.replace('.json', '_ape.json')))
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
