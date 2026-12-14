"""Absolute accuracy of every session of a long-term store against NCLT ground truth
(preregistered, roadmap "Store accuracy against ground truth").

  store_ape.py STORE BENCH OUT.json

STORE is store E (stores/lifelong_trace); BENCH the NCLT bench directory (runs, gt/). For each
session, its committed submaps in the store frame (as the export places them, after the height
corrections) get stamps from the session's own trajectory_optimized.tum (the pose nearest in the
session frame, within 0.05 m); the ground truth of that date is interpolated at those stamps.
One rigid transform (no scale, Umeyama) from the store frame to the ground-truth frame is fitted
to all sessions' submaps together, and each session's error after it is reported: RMSE 3D,
horizontal and vertical. Also, as context, the same after fitting each session on its own.
"""

import json
from pathlib import Path
import sys

import numpy as np

SHIFTS = {}  # session id -> per-submap store-frame translation (profile3d_eval.py), else none
RUNS = {'0000': 'runs/ate1_2012-01-15'}  # the base session; the others: lifelong_trace/run_<day>
# The NCLT dates of store E's sessions, in order (trace_chain.sh; a UTC date can be a day later).
DAYS = ['2012-01-15', '2012-01-22', '2012-02-02', '2012-02-05', '2012-02-18', '2012-03-17',
        '2012-03-25', '2012-03-31', '2012-05-11', '2012-05-26', '2012-06-15', '2012-08-04',
        '2012-08-20', '2012-09-28', '2012-10-28', '2012-11-04', '2012-11-16', '2012-11-17',
        '2012-12-01', '2013-02-23']


def umeyama(source, target):
    mu_s, mu_t = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((target - mu_t).T @ (source - mu_s))
    d = np.diag([1, 1, np.sign(np.linalg.det(u @ vt))])
    rotation = u @ d @ vt
    return rotation, mu_t - rotation @ mu_s


def collect(store, bench, days=None, runs=None, shifts=None):
    """Per session: its committed submap positions in the store frame (plus ``shifts``), and the
    ground truth at their stamps (see the module docstring)."""
    import tempfile
    from scipy.spatial import cKDTree
    from lidarslam.height_check import submap_poses

    days = days or DAYS
    runs = runs if runs is not None else RUNS
    shifts = SHIFTS if shifts is None else shifts
    sessions = store.sessions
    placed = submap_poses([store.session_dir(e['id']) for e in sessions],
                          [np.asarray(e.get('store_from_session', np.eye(4))) for e in sessions])
    data = {}
    for k, (entry, poses) in enumerate(zip(sessions, placed)):
        sid = entry['id']
        day = days[k]
        run = bench / runs.get(sid, f'lifelong_trace/run_{day}')
        with tempfile.TemporaryDirectory() as tmp:
            for f in store.session_dir(sid).iterdir():
                if f.name != 'store_submap_poses.npy':
                    (Path(tmp) / f.name).symlink_to(f.resolve())
            own = submap_poses([tmp], [np.eye(4)])[0][:, :3, 3]
        trajectory = np.loadtxt(run / 'trajectory_optimized.tum')
        distance, index = cKDTree(trajectory[:, 1:4]).query(own)
        matched = distance <= 0.05
        stamps = trajectory[index[matched], 0]
        gt = np.load(bench / 'gt' / f'{day}.npy')  # utime, x, y, z, ... (NCLT ground truth)
        t = gt[:, 0] * 1e-6 if gt[0, 0] > 1e12 else gt[:, 0]
        inside = (stamps >= t[0]) & (stamps <= t[-1])
        truth = np.stack([np.interp(stamps[inside], t, gt[:, c]) for c in (1, 2, 3)], 1)
        positions = poses[:, :3, 3].copy()
        if shifts.get(sid) is not None:
            positions = positions + shifts[sid]
        data[sid] = {'day': day, 'store': positions[matched][inside], 'truth': truth,
                     'stamps': stamps[inside], 'rotations': poses[matched][inside][:, :3, :3],
                     'index': np.arange(len(own))[matched][inside],
                     'submaps': int(len(own)), 'matched': int(matched.sum()),
                     'with_truth': int(inside.sum())}
    return data


def errors(store_xyz, truth, rotation, translation):
    """RMSE 3D, horizontal and vertical after the store-to-truth transform."""
    error = store_xyz @ rotation.T + translation - truth
    rms = lambda e: round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4)
    return {'rmse_m': rms(error), 'horizontal_rmse_m': rms(error[:, :2]),
            'vertical_rmse_m': rms(error[:, 2:])}


def main() -> int:
    from lidarslam.store import Store

    store, bench, out = Store.open(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    data = collect(store, bench)
    rotation, translation = umeyama(np.concatenate([v['store'] for v in data.values()]),
                                    np.concatenate([v['truth'] for v in data.values()]))
    report = {'sessions': []}
    for sid, v in data.items():
        aligned = v['store'] @ rotation.T + translation
        error = aligned - v['truth']
        r_own, t_own = umeyama(v['store'], v['truth'])
        own_error = v['store'] @ r_own.T + t_own - v['truth']
        rms = lambda e: round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4)
        report['sessions'].append({
            'session': sid, 'day': v['day'], 'submaps': v['submaps'], 'matched': v['matched'],
            'with_truth': v['with_truth'],
            'rmse_m': rms(error), 'horizontal_rmse_m': rms(error[:, :2]),
            'vertical_rmse_m': rms(error[:, 2:]),
            'own_fit_rmse_m': rms(own_error)})
    h = {s['session']: s['horizontal_rmse_m'] for s in report['sessions']}
    first = float(np.median([h[f'{k:04d}'] for k in range(1, 6)]))
    last = float(np.median([h[f'{k:04d}'] for k in range(15, 20)]))
    report['rule'] = {'first_five_horizontal_rmse_m': round(first, 4),
                      'last_five_horizontal_rmse_m': round(last, 4),
                      'degrades': bool(last > 1.5 * first and last - first > 0.10)}
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report['rule']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
