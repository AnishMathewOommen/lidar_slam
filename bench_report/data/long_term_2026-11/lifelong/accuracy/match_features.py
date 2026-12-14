"""Which per-match quantity tells wrong store-tracking corrections from right ones? (exploratory,
roadmap "What tells a wrong tracking match").

  match_features.py STORE BENCH POINTS_DIR OUT.json MATCH_DIR DAY ...

With POINTS_DIR "windows" the overlap is measured against the stored sessions' keyframe windows
(keyframe_windows.npz, placed by their store-frame submap poses), which a live session holds,
instead of store E's exported points.

Reads BENCH/accuracy/MATCH_DIR/<day>/matches/*.npz (one per registered tracking match, from a
diagnostic copy of relocalization.py: the keyframe window's thinned points in its level frame,
the predicted and registered store-frame poses of that frame, the keyframe odometry pose and the
stored reference keyframe). Each match is timed and given its ground truth as in match_truth.py.
Per match: the offset and yaw of the correction, and the fraction of the window's points within
0.3 m of store E's points (0.2 m voxels) placed at the prediction and at the registration.
Reported for the refused matches (offset above 0.20 m): the AUC of each quantity for telling the
ones the registration made worse (further from the truth than the prediction) from the rest.
"""

import json
from pathlib import Path
import sys

import numpy as np

GATE_M = 0.20
INLIER_M = 0.3
LEAF_M = 0.2


def auc(scores, labels):
    pos, neg = scores[labels], scores[~labels]
    if not len(pos) or not len(neg):
        return None
    greater = (pos[:, None] > neg[None, :]).sum() + 0.5 * (pos[:, None] == neg[None, :]).sum()
    return float(greater / (len(pos) * len(neg)))


def yaw(m):
    return float(np.arctan2(m[1, 0], m[0, 0]))


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from scipy.spatial import cKDTree
    from lidarslam import displacement as d
    from lidarslam.store import Store
    import store_ape

    store_dir, bench, points_dir, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
    match_dir, days = sys.argv[5], sys.argv[6:]
    base = store_ape.collect(Store.open(store_dir), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    if str(points_dir) == 'windows':
        from lidarslam.height_check import submap_poses
        store = Store.open(store_dir)
        sessions = store.sessions
        placed = submap_poses([store.session_dir(e['id']) for e in sessions],
                              [np.asarray(e.get('store_from_session', np.eye(4))) for e in sessions])
        merged = np.zeros((0, 3))
        for entry, poses in zip(sessions, placed):  # thinned in chunks: the windows are large
            with np.load(store.session_dir(entry['id']) / 'keyframe_windows.npz') as windows:
                names = windows.files
                for start in range(0, len(names), 50):
                    chunk = [windows[n].astype(np.float32) @ poses[int(n)][:3, :3].T.astype(np.float32)
                             + poses[int(n)][:3, 3].astype(np.float32) for n in names[start:start + 50]]
                    merged = d._voxel(np.concatenate([merged, d._voxel(np.concatenate(chunk).astype(np.float64), LEAF_M)]), LEAF_M)
        target = cKDTree(merged)
    else:
        target = cKDTree(d._voxel(np.concatenate([np.load(points_dir / f'{k:04d}.npz')['xyz'].astype(np.float64)
                                                  for k in range(20)]), LEAF_M))

    def overlap(points, pose):
        placed = points @ pose[:3, :3].T + pose[:3, 3]
        dist, _ = target.query(placed, distance_upper_bound=INLIER_M, workers=-1)
        return float(np.mean(np.isfinite(dist)))

    rows = []
    for day in days:
        root = bench / 'accuracy' / match_dir / day
        odometry = np.loadtxt(root / 'run' / 'odometry_tum.txt')
        tree = cKDTree(odometry[:, 1:4])
        gt = np.load(bench / 'gt' / f'{day}.npy')
        t = gt[:, 0] * 1e-6
        for path in sorted((root / 'matches').glob('*.npz')):
            m = np.load(path)
            dist, i = tree.query(m['odometry'][:3, 3])
            stamp = odometry[i, 0]
            if dist > 0.05 or not t[0] <= stamp <= t[-1]:
                continue
            truth = np.array([np.interp(stamp, t, gt[:, c]) for c in (1, 2, 3)])
            truth = rotation.T @ (truth - translation)
            prior, proposal = m['prior'], m['proposal']
            points = m['points'].astype(np.float64)
            dyaw = yaw(proposal) - yaw(prior)
            rows.append({
                'day': day, 'k': int(m['k']), 'points': int(len(points)),
                'offset_m': float(np.linalg.norm(proposal[:3, 3] - prior[:3, 3])),
                'yaw_deg': float(np.degrees(abs(np.arctan2(np.sin(dyaw), np.cos(dyaw))))),
                'overlap_prior': overlap(points, prior), 'overlap_proposal': overlap(points, proposal),
                'prior_error_m': float(np.linalg.norm((prior[:3, 3] - truth)[:2])),
                'proposal_error_m': float(np.linalg.norm((proposal[:3, 3] - truth)[:2]))})
        print(day, len(rows), flush=True)
    for r in rows:
        r['overlap_gain'] = r['overlap_proposal'] - r['overlap_prior']
        r['worse'] = r['proposal_error_m'] > r['prior_error_m']
    refused = [r for r in rows if r['offset_m'] > GATE_M]
    labels = np.array([r['worse'] for r in refused])
    report = {'matches': len(rows), 'refused': len(refused), 'refused_worse': int(labels.sum()),
              'auc_for_worse': {}}
    for key, sign in (('offset_m', 1), ('yaw_deg', 1), ('overlap_proposal', -1),
                      ('overlap_gain', -1), ('overlap_prior', -1), ('points', -1)):
        a = auc(sign * np.array([r[key] for r in refused]), labels)
        report['auc_for_worse'][key] = None if a is None else round(a, 4)
    with open(out, 'w') as f:
        json.dump({'summary': report, 'matches': rows}, f, indent=1)
    print(json.dumps(report, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
