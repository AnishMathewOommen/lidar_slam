"""Exploratory: per hold-out session, own-fit error of odometry vs optimized trajectory against GT,
drift per distance, and how often the GT path revisits itself (loop opportunities)."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parent))
import store_ape
bench = Path('.')  # run from the NCLT bench directory
for day in sys.argv[1:]:
    run = bench / 'accuracy/holdout2' / day / 'run'
    gt = np.load(bench / 'gt' / f'{day}.npy'); t = gt[:, 0] * 1e-6
    out = [day]
    for name in ('odometry_tum.txt', 'trajectory_optimized.tum'):
        tr = np.loadtxt(run / name)
        tr = tr[(tr[:, 0] >= t[0]) & (tr[:, 0] <= t[-1])]
        truth = np.stack([np.interp(tr[:, 0], t, gt[:, c]) for c in (1, 2, 3)], 1)
        r, tt = store_ape.umeyama(tr[:, 1:4], truth)
        e = tr[:, 1:4] @ r.T + tt - truth
        h = np.linalg.norm(e[:, :2], axis=1)
        # drift: fit on the first 20% only, error at the end
        n = max(len(tr) // 5, 10)
        r0, t0 = store_ape.umeyama(tr[:n, 1:4], truth[:n])
        end = np.linalg.norm((tr[-1, 1:4] @ r0.T + t0 - truth[-1])[:2])
        out.append(f'{name.split(".")[0][:4]}: rmse_h {np.sqrt((h**2).mean()):.2f} end_drift {end:.2f}')
    # path length and GT revisits (> 60 s apart, within 3 m)
    tr = np.loadtxt(run / 'trajectory_optimized.tum'); tr = tr[(tr[:, 0] >= t[0]) & (tr[:, 0] <= t[-1])]
    truth = np.stack([np.interp(tr[::10, 0], t, gt[:, c]) for c in (1, 2)], 1); ts = tr[::10, 0]
    length = np.linalg.norm(np.diff(truth, axis=0), axis=1).sum()
    pairs = cKDTree(truth).query_pairs(3.0, output_type='ndarray')
    revisit = pairs[np.abs(ts[pairs[:, 0]] - ts[pairs[:, 1]]) > 60]
    first_revisit = sorted(set(np.maximum(revisit[:, 0], revisit[:, 1]).tolist()))
    frac = len(first_revisit) / len(ts)
    out.append(f'len {length:.0f} m, dur {ts[-1]-ts[0]:.0f} s, revisited {frac:.0%} of samples'
               + (f', first at {ts[first_revisit[0]]-ts[0]:.0f} s' if first_revisit else ''))
    print(' | '.join(out), flush=True)
