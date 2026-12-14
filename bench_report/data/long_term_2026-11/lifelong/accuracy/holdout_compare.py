"""Compare hold-out arms against ground truth (roadmap, "Store tracking against drift on hold-out
sessions").

  holdout_compare.py STORE BENCH OUT.json BASE_DIR ARM_DIR DAY ...

For each day, the hold-out session as committed (session 0020) in BENCH/accuracy/BASE_DIR/<day>/E
(the baseline, holdout_run2.sh) and in BENCH/accuracy/ARM_DIR/<day>/E (holdout_track_run.sh),
scored as in holdout_profile_eval.py: horizontal RMSE after the store-to-truth transform fitted on
store E's twenty sessions as committed. A session committed without a store transform is not
scored.
"""

import json
from pathlib import Path
import sys
import tempfile

import numpy as np


def summary(log):
    """The JSON summary that live prints (a block from a line '{' to a line '}')."""
    lines = log.read_text().splitlines() if log.is_file() else []
    if '{' not in lines or '}' not in lines:
        return {}
    start = lines.index('{')
    end = lines.index('}', start)
    try:
        return json.loads('\n'.join(lines[start:end + 1]))
    except json.JSONDecodeError:
        return {}


def committed(root, bench, day, holdout):
    import store_ape
    from lidarslam.store import Store

    index = json.loads((root / 'E' / 'store.json').read_text())
    if len(index['sessions']) < 21 or 'store_from_session' not in index['sessions'][20]:
        return None, {'committed': len(index['sessions']) >= 21, 'anchored': False}
    entry = index['sessions'][20]
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / 'sessions').mkdir()
        (tmp / 'sessions' / entry['id']).symlink_to((root / 'E' / 'sessions' / entry['id']).resolve())
        alone = {k: v for k, v in entry.items() if k != 'map_change_evidence'}
        (tmp / 'store.json').write_text(json.dumps({**index, 'sessions': [alone], 'edits': []}))
        v = store_ape.collect(Store.open(tmp), bench, days=[day],
                              runs={entry['id']: f'accuracy/{holdout}/{day}/run'})[entry['id']]
    info = summary(root / 'live.log')
    return v, {'committed': True, 'anchored': True, 'submaps': v['submaps'],
               'with_truth': v['with_truth'],
               'tracking_observations': info.get('store_tracking_observations')}


def main() -> int:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import store_ape
    from lidarslam.store import Store

    store_dir, bench, out = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
    base_dir, arm_dir, days = sys.argv[4], sys.argv[5], sys.argv[6:]
    base = store_ape.collect(Store.open(store_dir), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    rows = []
    for day in days:
        row = {'day': day}
        for name, holdout in (('base', base_dir), ('arm', arm_dir)):
            v, info = committed(bench / 'accuracy' / holdout / day, bench, day, holdout)
            row[name] = info
            if v is not None:
                info.update(store_ape.errors(v['store'], v['truth'], rotation, translation))
        rows.append(row)
        print(row, flush=True)
    scored = [r for r in rows if r['arm']['anchored'] and r['base']['anchored']]
    report = {'sessions': rows}
    if scored:
        b = [r['base']['horizontal_rmse_m'] for r in scored]
        a = [r['arm']['horizontal_rmse_m'] for r in scored]
        change = (np.median(a) - np.median(b)) / np.median(b)
        rise = max(y - x for x, y in zip(b, a))
        report['rule'] = {'scored': len(scored), 'median_base_m': round(float(np.median(b)), 4),
                          'median_arm_m': round(float(np.median(a)), 4),
                          'change': round(float(change), 4), 'max_rise_m': round(float(rise), 4),
                          'holds': bool(len(scored) >= 4 and change <= -0.10 and rise <= 0.10)}
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report.get('rule')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
