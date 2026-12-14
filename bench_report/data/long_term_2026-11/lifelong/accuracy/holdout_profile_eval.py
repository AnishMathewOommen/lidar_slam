"""Shrunk 3D translation profile on hold-out sessions, against NCLT ground truth (preregistered,
roadmap "Shrunk 3D profile on hold-out sessions").

  holdout_profile_eval.py STORE BENCH POINTS_DIR OUT.json [HOLDOUT_DIR DAY ...]

STORE is store E; POINTS_DIR its sessions' points (<id>.npz). For each hold-out session that
holdout_run.sh appended to a copy of E (BENCH/accuracy/holdout/<day>/E, session 0020): its
committed submap positions, the 3D translation profile of profile3d_eval.py fitted against E's
twenty sessions, and the positions moved by FACTOR times it for FACTOR in 0 (as committed), 0.5
(halfway between the session's shape and the store's) and 1 (onto the store). The error is
measured after the store-to-truth transform fitted on E's twenty sessions as committed
(store_ape.py), the same for every factor.
"""

import json
from pathlib import Path
import sys

import numpy as np

FACTORS = (0.0, 0.5, 1.0)
DAYS = ['2012-02-04', '2012-02-12', '2012-02-19', '2012-04-29', '2013-01-10', '2013-04-05']


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import tempfile
    from scipy.spatial import cKDTree
    from lidarslam import displacement as d
    from lidarslam.store import Store
    import store_ape
    from profile3d_eval import KNOT_SUBMAPS, LEAF_M, fit_translation

    store_dir, bench, points_dir, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
    holdout = sys.argv[5] if len(sys.argv) > 5 else 'holdout'
    days = sys.argv[6:] or DAYS
    base = store_ape.collect(Store.open(store_dir), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    target = d._voxel(np.concatenate([np.load(points_dir / f'{k:04d}.npz')['xyz'].astype(np.float64)
                                      for k in range(20)]), LEAF_M)
    normals, curvature = d._batched_normals(target)
    keep = curvature <= d.MAX_CURVATURE
    target, normals = target[keep], normals[keep]
    tree = cKDTree(target)
    report = {'sessions': []}
    for day in days:
        root = bench / 'accuracy' / holdout / day
        index = json.loads((root / 'E' / 'store.json').read_text())
        if len(index['sessions']) < 21 or 'store_from_session' not in index['sessions'][20]:
            # not committed, or committed in its own frame (never anchored): not scored
            report['sessions'].append({'day': day, 'committed': len(index['sessions']) >= 21,
                                       'anchored': False})
            continue
        entry = index['sessions'][20]
        with tempfile.TemporaryDirectory() as tmp:  # a store of just that session
            tmp = Path(tmp)
            (tmp / 'sessions').mkdir()
            (tmp / 'sessions' / entry['id']).symlink_to((root / 'E' / 'sessions' / entry['id']).resolve())
            # its change evidence refers to E's sessions, which this store does not hold
            alone = {k: v for k, v in entry.items() if k != 'map_change_evidence'}
            single = {**index, 'sessions': [alone], 'edits': []}
            (tmp / 'store.json').write_text(json.dumps(single))
            one = Store.open(tmp)
            points = one.points()
            xyz, submap = points['xyz'].astype(np.float64), points['submap']
            data = store_ape.collect(one, bench, days=[day], runs={entry['id']: f'accuracy/{holdout}/{day}/run'})
        count = int(submap.max()) + 1
        knots, values = [], []
        for knot in range(0, count, KNOT_SUBMAPS):
            window = np.abs(submap.astype(np.int64) - knot) <= KNOT_SUBMAPS
            local = d._voxel(xyz[window], LEAF_M) if window.any() else np.zeros((0, 3))
            if len(local) < 500:
                continue
            _, c = d._batched_normals(local)
            t = fit_translation(local[c <= d.MAX_CURVATURE], target, normals, tree)
            if t is not None:
                knots.append(knot)
                values.append(t)
        profile = (np.stack([np.interp(np.arange(count), knots, np.array(values)[:, c]) for c in range(3)], 1)
                   if knots else np.zeros((count, 3)))
        v = data[entry['id']]
        row = {'day': day, 'committed': True, 'submaps': v['submaps'], 'with_truth': v['with_truth'],
               'knots': len(knots),
               'shift_m_p50': round(float(np.median(np.linalg.norm(profile, axis=1))), 4)}
        for factor in FACTORS:
            moved = v['store'] + factor * profile[v['index']]
            row[f'factor_{factor}'] = store_ape.errors(moved, v['truth'], rotation, translation)
        report['sessions'].append(row)
        print(row, flush=True)
    committed = [r for r in report['sessions'] if r.get('anchored', True) and r['committed']]
    h = lambda f: [r[f'factor_{f}']['horizontal_rmse_m'] for r in committed]
    if committed:
        none, half, full = (float(np.median(h(f))) for f in FACTORS)
        rise = max(b - a for a, b in zip(h(0.0), h(0.5)))
        report['rule'] = {'committed': len(committed), 'median_none_m': round(none, 4),
                          'median_half_m': round(half, 4), 'median_full_m': round(full, 4),
                          'half_change': round((half - none) / none, 4),
                          'half_max_rise_m': round(float(rise), 4),
                          'holds': bool(len(committed) >= 4 and (half - none) / none <= -0.10
                                        and rise <= 0.10)}
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report.get('rule')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
