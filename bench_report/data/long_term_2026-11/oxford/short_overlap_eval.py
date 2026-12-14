"""Score the short-overlap height offset (preregistered, roadmap "A height offset for updates that
overlap the store briefly").

  short_overlap_eval.py BENCH GT_DIR OUT.json SITE ...

BENCH/<site>/store with BENCH/<site>/chain.jsonl (short_overlap_chain.sh); GT_DIR/<sequence>/
gt-tum.txt. The store-to-truth transform of each site is fitted on its first session only.
"""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'lifelong' / 'accuracy')]
import spires_ape  # noqa: E402
from store_ape import umeyama  # noqa: E402

BAND = (10, 19)


def rmse(error):
    return round(float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))), 4)


def main(bench, gt_dir, out, *sites):
    from lidarslam.store import Store
    rows = []
    for site in sites:
        root = Path(bench) / site
        chain = [json.loads(line) for line in (root / 'chain.jsonl').read_text().splitlines() if line]
        committed = [c for c in chain if c.get('store_session') is not None]
        store = Store.open(root / 'store')
        sequences = {c['store_session']: c['sequence'] for c in committed}
        order = [sequences[e['id']] for e in store.sessions]
        data = spires_ape.collect(store, gt_dir, order)
        base_id = store.sessions[0]['id']
        if base_id not in data:
            rows.append({'site': site, 'error': 'first session has no ground truth'})
            continue
        rotation, translation = umeyama(data[base_id]['store'], data[base_id]['truth'])
        for c in chain:
            row = {'site': site, 'sequence': c['sequence'], 'session': c.get('store_session'),
                   'refused': c.get('store_refused'), 'height_check': c.get('store_height_check'),
                   'tilt': (c.get('store_tilt_correction') or {}).get('corrected'),
                   'profile': (c.get('store_height_profile') or {}).get('corrected')}
            v = data.get(c.get('store_session'))
            if v is None or c.get('store_session') == base_id:
                row['first'] = c.get('store_session') == base_id
                rows.append(row)
                continue
            error = v['store'] @ rotation.T + translation - v['truth']
            row.update({'with_truth': v['with_truth'], 'horizontal_rmse_m': rmse(error[:, :2]),
                        'vertical_rmse_m': rmse(error[:, 2:])})
            check = c.get('store_height_check') or {}
            compared = check.get('compared_submaps') or 0
            if BAND[0] <= compared <= BAND[1] and not row['tilt'] and not row['profile']:
                shifted = v['store'] - np.array([0, 0, check['median_dz_m']])
                error = shifted @ rotation.T + translation - v['truth']
                row.update({'in_band': True, 'vertical_rmse_after_m': rmse(error[:, 2:])})
            rows.append(row)
    band = [r for r in rows if r.get('in_band')]
    rule = {'in_band': len(band)}
    if len(band) >= 2:
        b = float(np.median([r['vertical_rmse_m'] for r in band]))
        a = float(np.median([r['vertical_rmse_after_m'] for r in band]))
        rise = max(r['vertical_rmse_after_m'] - r['vertical_rmse_m'] for r in band)
        rule.update({'median_before_m': round(b, 4), 'median_after_m': round(a, 4),
                     'change': round(a / b - 1, 4), 'max_rise_m': round(float(rise), 4),
                     'verdict': 'helps' if a <= 0.8 * b and rise <= 0.05 else 'does_not_hold'})
    else:
        rule['verdict'] = 'undecided'
    json.dump({'updates': rows, 'rule': rule}, open(out, 'w'), indent=1)
    print(json.dumps(rule))


if __name__ == '__main__':
    main(*sys.argv[1:])
