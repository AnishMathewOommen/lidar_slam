"""Were the refused store-tracking matches right? (preregistered, roadmap "Were the refused
tracking matches right?").

  match_truth.py STORE BENCH OUT.json MATCH_DIR DAY ...

Reads BENCH/accuracy/MATCH_DIR/<day>/matches.jsonl (one line per registered tracking match:
keyframe odometry position, predicted and registered store-frame positions and yaws; logged by a
diagnostic copy of relocalization.py) and times each match by the nearest pose of that run's
odometry_tum.txt (within 0.05 m). Its ground truth is taken into the store frame by the inverse of
store E's store-to-truth transform (store_ape.py). Refused matches are those registered more than
0.20 m from the prediction.
"""

import json
from pathlib import Path
import sys

import numpy as np

GATE_M = 0.20


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from scipy.spatial import cKDTree
    from lidarslam.store import Store
    import store_ape

    store_dir, bench, out, match_dir, days = sys.argv[1], Path(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5:]
    base = store_ape.collect(Store.open(store_dir), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    rows = []
    for day in days:
        root = bench / 'accuracy' / match_dir / day
        matches = [json.loads(line) for line in (root / 'matches.jsonl').read_text().splitlines()]
        odometry = np.loadtxt(root / 'run' / 'odometry_tum.txt')
        distance, index = cKDTree(odometry[:, 1:4]).query([m['odometry'] for m in matches])
        gt = np.load(bench / 'gt' / f'{day}.npy')
        t = gt[:, 0] * 1e-6
        for m, dist, i in zip(matches, distance, index):
            stamp = odometry[i, 0]
            if dist > 0.05 or not t[0] <= stamp <= t[-1]:
                continue
            truth = np.array([np.interp(stamp, t, gt[:, c]) for c in (1, 2, 3)])
            truth = rotation.T @ (truth - translation)  # into the store frame
            prior, proposal = np.array(m['prior']), np.array(m['proposal'])
            rows.append({'day': day, 'k': m['k'], 'stamp': float(stamp),
                         'offset_m': round(float(np.linalg.norm(proposal - prior)), 4),
                         'prior_error_m': round(float(np.linalg.norm((prior - truth)[:2])), 4),
                         'proposal_error_m': round(float(np.linalg.norm((proposal - truth)[:2])), 4)})
    refused = [r for r in rows if r['offset_m'] > GATE_M]
    gain = np.array([r['prior_error_m'] - r['proposal_error_m'] for r in refused])
    summary = {'matches': len(rows), 'refused_count': len(refused)}
    for name, subset in (('refused', refused), ('accepted', [r for r in rows if r['offset_m'] <= GATE_M])):
        g = np.array([r['prior_error_m'] - r['proposal_error_m'] for r in subset])
        if len(g):
            summary[name] = {'closer_fraction': round(float(np.mean(g > 0)), 4),
                             'median_gain_m': round(float(np.median(g)), 4),
                             'median_prior_error_m': round(float(np.median([r['prior_error_m'] for r in subset])), 4),
                             'median_proposal_error_m': round(float(np.median([r['proposal_error_m'] for r in subset])), 4)}
    per_day = {}
    for day in days:
        g = np.array([r['prior_error_m'] - r['proposal_error_m'] for r in refused if r['day'] == day])
        if len(g):
            per_day[day] = {'refused': int(len(g)), 'closer_fraction': round(float(np.mean(g > 0)), 4),
                            'median_gain_m': round(float(np.median(g)), 4)}
    summary['per_day'] = per_day
    summary['holds'] = bool(len(gain) and np.mean(gain > 0) >= 0.70 and np.median(gain) >= 0.20)
    with open(out, 'w') as f:
        json.dump({'rule': summary, 'matches': rows}, f, indent=1)
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
