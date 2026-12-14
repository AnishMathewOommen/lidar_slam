"""Can a session's distorted stretches be found without ground truth? (preregistered, roadmap
"Finding distorted stretches without ground truth").

  drift_detect.py STORE BENCH POINTS_DIR OUT.json HOLDOUT_DIR DAY ...

For each hold-out session appended to its own copy of store E (BENCH/accuracy/HOLDOUT_DIR/<day>/E,
session 0020; holdout_run2.sh), its committed points (store frame) are cut into windows of 30
submaps. The score of a window, with no ground truth: the fraction of its points (0.2 m voxels)
within 0.3 m of store E's twenty sessions' points. The label, from ground truth: the window is
distorted when the mean horizontal error of its submaps after E's store-to-truth transform
(store_ape.py) exceeds 1.0 m. Windows with fewer than 10 submaps with truth or 500 points are left
out. Reported: the AUC of (1 - score) for the label, and the recall and false-alarm rate when a
window is flagged below a score of 0.5.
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
FLAG_BELOW = 0.5


def auc(scores, labels):
    """Probability that a distorted window scores above a fine one (ties count half)."""
    pos, neg = scores[labels], scores[~labels]
    if not len(pos) or not len(neg):
        return None
    greater = (pos[:, None] > neg[None, :]).sum() + 0.5 * (pos[:, None] == neg[None, :]).sum()
    return float(greater / (len(pos) * len(neg)))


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
    target = d._voxel(np.concatenate([np.load(points_dir / f'{k:04d}.npz')['xyz'].astype(np.float64)
                                      for k in range(20)]), LEAF_M)
    tree = cKDTree(target)
    windows = []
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
        for start in range(0, int(submap.max()) + 1, WINDOW_SUBMAPS):
            inside = (v['index'] >= start) & (v['index'] < start + WINDOW_SUBMAPS)
            local = d._voxel(xyz[(submap >= start) & (submap < start + WINDOW_SUBMAPS)], LEAF_M)
            if inside.sum() < 10 or len(local) < 500:
                continue
            distance, _ = tree.query(local, distance_upper_bound=INLIER_M)
            error = float(horizontal[inside].mean())
            windows.append({'day': day, 'start': start, 'points': int(len(local)),
                            'score': round(float(np.mean(np.isfinite(distance))), 4),
                            'error_m': round(error, 4), 'distorted': bool(error > DISTORTED_M)})
            print(windows[-1], flush=True)
    score = np.array([w['score'] for w in windows])
    label = np.array([w['distorted'] for w in windows])
    flagged = score < FLAG_BELOW
    area = auc(1.0 - score, label)
    report = {'windows': windows, 'rule': {
        'windows': len(windows), 'distorted': int(label.sum()),
        'auc': None if area is None else round(area, 4),
        'recall_at_0.5': round(float(flagged[label].mean()), 4) if label.any() else None,
        'false_alarm_at_0.5': round(float(flagged[~label].mean()), 4) if (~label).any() else None,
        'holds': bool(area is not None and label.sum() >= 5 and area >= 0.80)}}
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report['rule']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
