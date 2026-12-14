"""Ceiling of re-optimizing store E's sessions together (preregistered, roadmap "How much could
re-optimizing the sessions together gain?").

  consensus_ceiling.py STORE BENCH OUT.json
"""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from store_ape import collect, umeyama  # noqa: E402

PLACE_M = 3.0
MIN_OTHERS = 3


def main(store_path, bench, out):
    from lidarslam.store import Store
    data = collect(Store.open(store_path), Path(bench))
    rotation, translation = umeyama(np.concatenate([v['store'] for v in data.values()]),
                                    np.concatenate([v['truth'] for v in data.values()]))
    ids = list(data)
    error = {s: (data[s]['store'] @ rotation.T + translation - data[s]['truth'])[:, :2] for s in ids}
    trees = {s: cKDTree(data[s]['truth'][:, :2]) for s in ids}
    report, pairs, total, covered = {'sessions': []}, [], 0, 0
    for s in ids:
        ceiling = error[s].copy()
        for i, p in enumerate(data[s]['truth'][:, :2]):
            others = []
            for o in ids:
                if o == s:
                    continue
                d, j = trees[o].query(p)
                if d <= PLACE_M:
                    others.append(error[o][j])
            total += 1
            if len(others) >= MIN_OTHERS:
                covered += 1
                ceiling[i] = np.mean([error[s][i]] + others, axis=0)
                pairs.extend((error[s][i], e) for e in others)
        rms = lambda e: round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4)
        report['sessions'].append({'session': s, 'day': data[s]['day'],
                                   'horizontal_rmse_m': rms(error[s]), 'ceiling_m': rms(ceiling)})
    a = np.array([p[0] for p in pairs])
    b = np.array([p[1] for p in pairs])
    now = float(np.median([r['horizontal_rmse_m'] for r in report['sessions']]))
    ceil = float(np.median([r['ceiling_m'] for r in report['sessions']]))
    report['summary'] = {
        'median_now_m': round(now, 4), 'median_ceiling_m': round(ceil, 4),
        'change': round(ceil / now - 1, 4), 'covered_fraction': round(covered / total, 4),
        'error_correlation_x': round(float(np.corrcoef(a[:, 0], b[:, 0])[0, 1]), 4),
        'error_correlation_y': round(float(np.corrcoef(a[:, 1], b[:, 1])[0, 1]), 4),
        'worth_building': bool(ceil <= 0.75 * now and covered / total >= 0.60)}
    json.dump(report, open(out, 'w'), indent=1)
    print(json.dumps(report['summary']))


if __name__ == '__main__':
    main(*sys.argv[1:4])
