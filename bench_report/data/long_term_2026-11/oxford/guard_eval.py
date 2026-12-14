"""Score the short-overlap guard (preregistered, roadmap "Only a height offset when the overlap is
short").

  guard_eval.py BENCH GT_DIR OUT.json SITE ...

For each site chain (BENCH/<site>/store, chain.jsonl), every update scored against ground truth
as committed (the current corrections) and as the guard would place it: with 10-49 submaps
compared at the anchor transform, that transform shifted down by their median height difference.
"""
import json
from pathlib import Path
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'lifelong' / 'accuracy')]
import spires_ape  # noqa: E402
from store_ape import umeyama  # noqa: E402

GUARD = 50
MIN_OFFSET = 10


def rmse(error):
    return round(float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))), 4)


def uncorrected_poses(store, entry):
    from lidarslam.height_check import submap_poses
    with tempfile.TemporaryDirectory() as tmp:
        for f in store.session_dir(entry['id']).iterdir():
            if f.name != 'store_submap_poses.npy':
                (Path(tmp) / f.name).symlink_to(f.resolve())
        # Without a correction the anchor transform is the committed one.
        anchor = entry.get('store_from_session_uncorrected', entry['store_from_session'])
        return submap_poses([tmp], [np.asarray(anchor)])[0]


def main(bench, gt_dir, out, *sites):
    from lidarslam.height_check import height_differences, submap_poses
    from lidarslam.store import Store
    rows = []
    for site in sites:
        root = Path(bench) / site
        chain = [json.loads(line) for line in (root / 'chain.jsonl').read_text().splitlines() if line]
        store = Store.open(root / 'store')
        entries = store.sessions
        sequences = {c['store_session']: c['sequence'] for c in chain if c.get('store_session')}
        data = spires_ape.collect(store, gt_dir, [sequences[e['id']] for e in entries])
        committed = submap_poses([store.session_dir(e['id']) for e in entries],
                                 [np.asarray(e.get('store_from_session', np.eye(4))) for e in entries])
        base = entries[0]['id']
        rotation, translation = umeyama(data[base]['store'], data[base]['truth'])
        for k, entry in enumerate(entries[1:], start=1):
            row = {'site': site, 'sequence': sequences[entry['id']], 'session': entry['id']}
            if 'store_from_session' not in entry or entry['id'] not in data:
                row['scored'] = False
                rows.append(row)
                continue
            v = data[entry['id']]
            at_anchor = uncorrected_poses(store, entry)[:, :3, 3]
            reference = np.concatenate([p[:, :3, 3] for p in committed[:k]])
            dz = height_differences(reference, at_anchor)
            current = v['store']
            guarded = current
            if len(dz) < GUARD:
                guarded = at_anchor[v['index']] - ([0, 0, float(np.median(dz))] if len(dz) >= MIN_OFFSET
                                                   else 0)
            row.update({'scored': True, 'compared_at_anchor': int(len(dz)),
                        'median_dz_at_anchor_m': round(float(np.median(dz)), 4) if len(dz) else None,
                        'guarded': bool(len(dz) < GUARD),
                        'horizontal_rmse_m': rmse((current @ rotation.T + translation - v['truth'])[:, :2]),
                        'vertical_rmse_current_m': rmse((current @ rotation.T + translation - v['truth'])[:, 2:]),
                        'vertical_rmse_guard_m': rmse((guarded @ rotation.T + translation - v['truth'])[:, 2:])})
            rows.append(row)
    band = [r for r in rows if r.get('scored') and MIN_OFFSET <= r['compared_at_anchor'] < GUARD]
    rule = {'in_band': len(band)}
    if len(band) >= 2:
        b = float(np.median([r['vertical_rmse_current_m'] for r in band]))
        a = float(np.median([r['vertical_rmse_guard_m'] for r in band]))
        rise = max(r['vertical_rmse_guard_m'] - r['vertical_rmse_current_m'] for r in band)
        rule.update({'median_current_m': round(b, 4), 'median_guard_m': round(a, 4),
                     'change': round(a / b - 1, 4), 'max_rise_m': round(float(rise), 4),
                     'verdict': 'helps' if a <= 0.8 * b and rise <= 0.05 else 'does_not_hold'})
    else:
        rule['verdict'] = 'undecided'
    json.dump({'updates': rows, 'rule': rule}, open(out, 'w'), indent=1)
    print(json.dumps(rule))


if __name__ == '__main__':
    main(*sys.argv[1:])
