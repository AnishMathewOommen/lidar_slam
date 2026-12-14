"""Re-optimize a new session (0020) of a store against store E's twenty sessions, on the second
stretches (preregistered, roadmap "Re-optimizing a new session against the store, on new
stretches").

  reopt_new.py BENCH OUT.json ARM_DIR DAY ...

For each day, BENCH/accuracy/ARM_DIR/<day>/E is the store with the new session; the re-optimized
poses go to BENCH/accuracy/ARM_DIR/<day>/reopt/0020.npy.
"""
import json
import multiprocessing
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reopt_loo  # noqa: E402
from reopt_loo import MIN_OBSERVATIONS  # noqa: E402

NEW = 20


def _day(args):
    bench, arm, day = args
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    root = Path(bench) / 'accuracy' / arm / day
    store = Store.open(root / 'E')
    entries = store.sessions
    dirs = [str(store.session_dir(e['id'])) for e in entries]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries]
    work = root / 'reopt'
    work.mkdir(exist_ok=True)
    reopt_loo._init(dict(dirs=dirs, transforms=transforms, placed=submap_poses(dirs, transforms),
                         work=str(work)))
    return reopt_loo._session(NEW)


def main(bench, out, arm, *days):
    import holdout_compare
    import store_ape
    from lidarslam.store import Store
    bench = Path(bench)
    with multiprocessing.get_context('spawn').Pool(4) as pool:
        stats = pool.map(_day, [(str(bench), arm, d) for d in days], chunksize=1)
    base = store_ape.collect(Store.open(bench / 'stores' / 'lifelong_trace'), bench)
    rotation, translation = store_ape.umeyama(np.concatenate([v['store'] for v in base.values()]),
                                              np.concatenate([v['truth'] for v in base.values()]))
    rows = []
    for day, stat in zip(days, stats):
        v, _ = holdout_compare.committed(bench / 'accuracy' / arm / day, bench, day, arm)
        new = np.load(bench / 'accuracy' / arm / day / 'reopt' / f'{NEW:04d}.npy')[v['index'], :3, 3]
        before = store_ape.errors(v['store'], v['truth'], rotation, translation)
        after = store_ape.errors(new, v['truth'], rotation, translation)
        rows.append({**stat, 'day': day, 'horizontal_rmse_before_m': before['horizontal_rmse_m'],
                     'horizontal_rmse_after_m': after['horizontal_rmse_m']})
        print(rows[-1], flush=True)
    b = [r['horizontal_rmse_before_m'] for r in rows]
    a = [r['horizontal_rmse_after_m'] for r in rows]
    enough = sum(r['kept'] >= MIN_OBSERVATIONS for r in rows)
    change = float(np.median(a) / np.median(b) - 1)
    rise = max(y - x for x, y in zip(b, a))
    report = {'sessions': rows, 'rule': {
        'enough_observations': enough, 'median_before_m': round(float(np.median(b)), 4),
        'median_after_m': round(float(np.median(a)), 4), 'change': round(change, 4),
        'max_rise_m': round(float(rise), 4),
        'holds': bool(enough >= 3 and change <= -0.10 and rise <= 0.10)}}
    json.dump(report, open(out, 'w'), indent=1)
    print(json.dumps(report['rule']))


if __name__ == '__main__':
    main(*sys.argv[1:])
