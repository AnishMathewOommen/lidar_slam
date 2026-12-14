"""Re-optimize each session of an Oxford Spires store against the others and score it against
ground truth (preregistered, roadmap "Re-optimizing sessions at the second site, against ground
truth").

  spires_reopt.py STORE GT_DIR OUT.json WORK_DIR SEQUENCE ...
"""
import json
import multiprocessing
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'lifelong' / 'accuracy')]
import reopt_loo  # noqa: E402
import spires_ape  # noqa: E402

FAR_M = 0.50


def main(store_path, gt_dir, out, work, *sequences):
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    store = Store.open(store_path)
    entries = store.sessions
    dirs = [str(store.session_dir(e['id'])) for e in entries]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries]
    Path(work).mkdir(parents=True, exist_ok=True)
    shared = dict(dirs=dirs, transforms=transforms, placed=submap_poses(dirs, transforms), work=str(work))
    with multiprocessing.get_context('spawn').Pool(4, initializer=reopt_loo._init,
                                                    initargs=(shared,)) as pool:
        stats = pool.map(reopt_loo._session, range(len(dirs)), chunksize=1)
    data = spires_ape.collect(store, gt_dir, sequences)
    rotation, translation = spires_ape.transform(data)
    rows = []
    by_id = {s['session']: s for s in stats}
    for sid, v in data.items():
        stat = by_id[sid]
        new = np.load(Path(work) / f'{sid}.npy')[v['index'], :3, 3]
        rows.append({**stat, 'sequence': v['sequence'], 'with_truth': v['with_truth'],
                     'horizontal_rmse_before_m': spires_ape.horizontal_rmse(v['store'], v['truth'],
                                                                            rotation, translation),
                     'horizontal_rmse_after_m': spires_ape.horizontal_rmse(new, v['truth'],
                                                                           rotation, translation)})
    far = [r for r in rows if r['horizontal_rmse_before_m'] >= FAR_M]
    rise = max(r['horizontal_rmse_after_m'] - r['horizontal_rmse_before_m'] for r in rows)
    rule = {'far_off': [r['sequence'] for r in far], 'max_rise_m': round(float(rise), 4)}
    if far:
        b = float(np.median([r['horizontal_rmse_before_m'] for r in far]))
        a = float(np.median([r['horizontal_rmse_after_m'] for r in far]))
        rule.update({'far_median_before_m': round(b, 4), 'far_median_after_m': round(a, 4),
                     'change': round(a / b - 1, 4),
                     'holds': bool(all(r['kept'] >= reopt_loo.MIN_OBSERVATIONS for r in far) and
                                   a <= 0.9 * b and rise <= 0.10)})
    else:
        rule['holds'] = None
    json.dump({'sessions': rows, 'rule': rule}, open(out, 'w'), indent=1)
    print(json.dumps(rule))


if __name__ == '__main__':
    main(*sys.argv[1:])
