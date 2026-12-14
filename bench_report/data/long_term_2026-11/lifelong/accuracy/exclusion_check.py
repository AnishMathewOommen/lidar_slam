"""Keeping distorted stretches out of the store, without ground truth (preregistered, roadmap
"Keeping distorted stretches out of the store").

  exclusion_check.py STORE BENCH POINTS_DIR OUT.json HOLDOUT_DIR DAY ...

1. Threshold, on store E: each of its twenty sessions is cut into windows of 30 submaps; a
   window's score is the fraction of its points (0.2 m voxels) within 0.3 m of the points of the
   other nineteen sessions (POINTS_DIR/<id>.npz, store frame). A window is distorted when the mean
   horizontal error of its submaps after the store-to-truth transform (store_ape.py) exceeds
   1.0 m. The threshold is the score that maximizes recall minus false-alarm rate (Youden's J)
   over those windows; a window is flagged when its score is below it.
2. Test, on the hold-out sessions (BENCH/accuracy/HOLDOUT_DIR/<day>/E, session 0020, as
   drift_detect.py, scored against all twenty sessions): the submaps of flagged windows are left
   out. Reported: the pooled horizontal RMSE of all and of the kept submaps, the kept fraction,
   and the recall and false alarms on the hold-out windows.
"""

import json
from pathlib import Path
import sys
import tempfile

import numpy as np

WINDOW_SUBMAPS = 30
LEAF_M = 0.2
INLIER_M = 0.3
DISTORTED_M = 1.0
MIN_SUBMAPS = 10
MIN_POINTS = 500


def youden(scores, labels):
    best = (-np.inf, None)
    for t in np.unique(scores):
        flagged = scores < t
        j = flagged[labels].mean() - flagged[~labels].mean()
        if j > best[0]:
            best = (j, float(t))
    return best


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from scipy.spatial import cKDTree
    from lidarslam import displacement as d
    from lidarslam.store import Store
    import store_ape

    store_dir, bench, points_dir, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
    holdout, days = sys.argv[5], sys.argv[6:]
    base = store_ape.collect(Store.open(store_dir), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    ids = sorted(base)
    clouds = {}
    for sid in ids:
        data = np.load(points_dir / f'{sid}.npz')
        clouds[sid] = (data['xyz'].astype(np.float64), data['submap'].astype(np.int64))
    trees = {sid: cKDTree(d._voxel(clouds[sid][0], LEAF_M)) for sid in ids}

    def near_others(points, own):
        found = np.zeros(len(points), bool)
        for sid in ids:
            if sid == own or found.all():
                continue
            rest = ~found
            dist, _ = trees[sid].query(points[rest], distance_upper_bound=INLIER_M, workers=-1)
            found[np.flatnonzero(rest)[np.isfinite(dist)]] = True
        return found.mean()

    store_windows = []
    for sid in ids:
        v = base[sid]
        horizontal = np.linalg.norm((v['store'] @ rotation.T + translation - v['truth'])[:, :2], axis=1)
        xyz, submap = clouds[sid]
        for start in range(0, int(submap.max()) + 1, WINDOW_SUBMAPS):
            mask = (v['index'] >= start) & (v['index'] < start + WINDOW_SUBMAPS)
            local = d._voxel(xyz[(submap >= start) & (submap < start + WINDOW_SUBMAPS)], LEAF_M)
            if mask.sum() < MIN_SUBMAPS or len(local) < MIN_POINTS:
                continue
            error = float(horizontal[mask].mean())
            store_windows.append({'session': sid, 'start': start,
                                  'score': round(float(near_others(local, sid)), 4),
                                  'error_m': round(error, 4), 'distorted': bool(error > DISTORTED_M)})
        print(sid, len(store_windows), flush=True)
    scores = np.array([w['score'] for w in store_windows])
    labels = np.array([w['distorted'] for w in store_windows])
    j, threshold = youden(scores, labels) if labels.any() and (~labels).any() else (None, None)
    report = {'store_windows': store_windows,
              'threshold': {'distorted': int(labels.sum()), 'windows': len(store_windows),
                            'youden_j': None if j is None else round(float(j), 4),
                            'score_below': threshold}}
    print(report['threshold'], flush=True)

    target = cKDTree(d._voxel(np.concatenate([clouds[sid][0] for sid in ids]), LEAF_M))
    all_errors, kept_errors, rows = [], [], []
    for day in days:
        root = bench / 'accuracy' / holdout / day
        index = json.loads((root / 'E' / 'store.json').read_text())
        if len(index['sessions']) < 21 or 'store_from_session' not in index['sessions'][20]:
            continue
        entry = index['sessions'][20]
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            (tmp / 'sessions').mkdir()
            (tmp / 'sessions' / entry['id']).symlink_to((root / 'E' / 'sessions' / entry['id']).resolve())
            alone = {k: v for k, v in entry.items() if k != 'map_change_evidence'}
            (tmp / 'store.json').write_text(json.dumps({**index, 'sessions': [alone], 'edits': []}))
            one = Store.open(tmp)
            points = one.points()
            xyz, submap = points['xyz'].astype(np.float64), points['submap'].astype(np.int64)
            v = store_ape.collect(one, bench, days=[day],
                                  runs={entry['id']: f'accuracy/{holdout}/{day}/run'})[entry['id']]
        horizontal = np.linalg.norm((v['store'] @ rotation.T + translation - v['truth'])[:, :2], axis=1)
        keep = np.ones(len(horizontal), bool)
        for start in range(0, int(submap.max()) + 1, WINDOW_SUBMAPS):
            mask = (v['index'] >= start) & (v['index'] < start + WINDOW_SUBMAPS)
            local = d._voxel(xyz[(submap >= start) & (submap < start + WINDOW_SUBMAPS)], LEAF_M)
            if mask.sum() < MIN_SUBMAPS or len(local) < MIN_POINTS:
                continue
            dist, _ = target.query(local, distance_upper_bound=INLIER_M, workers=-1)
            score = float(np.mean(np.isfinite(dist)))
            error = float(horizontal[mask].mean())
            flagged = threshold is not None and score < threshold
            keep[mask] &= not flagged
            rows.append({'day': day, 'start': start, 'score': round(score, 4),
                         'error_m': round(error, 4), 'distorted': bool(error > DISTORTED_M),
                         'flagged': bool(flagged)})
        all_errors.append(horizontal)
        kept_errors.append(horizontal[keep])
        print(day, int(keep.sum()), len(keep), flush=True)
    rms = lambda e: float(np.sqrt(np.mean(e ** 2))) if len(e) else None
    every, kept = np.concatenate(all_errors), np.concatenate(kept_errors)
    distorted = np.array([r['distorted'] for r in rows])
    flagged = np.array([r['flagged'] for r in rows])
    result = {'all_rmse_m': round(rms(every), 4), 'kept_rmse_m': round(rms(kept), 4),
              'kept_fraction': round(len(kept) / len(every), 4),
              'change': round(rms(kept) / rms(every) - 1, 4),
              'recall': round(float(flagged[distorted].mean()), 4) if distorted.any() else None,
              'false_alarm': round(float(flagged[~distorted].mean()), 4) if (~distorted).any() else None}
    result['holds'] = bool(threshold is not None and labels.sum() >= 5 and
                           result['change'] <= -0.20 and result['kept_fraction'] >= 0.80)
    report.update({'holdout_windows': rows, 'rule': result})
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(result))
    return 0


if __name__ == '__main__':
    sys.exit(main())
