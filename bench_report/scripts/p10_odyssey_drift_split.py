#!/usr/bin/env python3
"""Split an Odyssey odometry's error into horizontal and vertical parts (diagnostic, not a gate).

  p10_odyssey_drift_split.py REF_DIR NAME=odometry_tum.txt [NAME=odometry_tum.txt ...]

Per run: path-length ratio against the reference; ATE after SE(3) alignment split into horizontal and vertical RMS;
the start-anchored height error dz = (z_est - z_est0) - (z_ref - z_ref0) at the quarter points of the path; and the
fit dz = a * (z_ref - z_ref0) + b * distance_km + c (a < 0: the odometry under-reports climbs; b: grade bias).
Estimates are interpolated at the reference stamps (p10_screen_odyssey.sh's convention).
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_score import umeyama  # noqa: E402


def load(traj, ref):
    stamps = np.loadtxt(f'{ref}/lidar_stamps.txt', dtype=np.int64)
    P = np.loadtxt(f'{ref}/lidar_poses_ref.txt', ndmin=2)
    t0 = int(stamps[0])
    rt, rp = (stamps - t0) * 1e-9, P[:, [3, 7, 11]]
    sec = []
    for line in open(traj):
        if line.strip():
            a, b = (line.split(None, 1)[0].split('.') + ['0'])[:2]
            sec.append((int(a) * 10**9 + int(b.ljust(9, '0')[:9]) - t0) * 1e-9)
    sec, e = np.array(sec), np.loadtxt(traj, ndmin=2)
    m = (rt >= sec[0]) & (rt <= sec[-1])
    return rp[m], np.stack([np.interp(rt[m], sec, e[:, i]) for i in (1, 2, 3)], 1)


def main():
    ref = sys.argv[1]
    for arg in sys.argv[2:]:
        name, traj = arg.split('=', 1)
        r, e = load(traj, ref)
        step = np.linalg.norm(np.diff(r, axis=0), axis=1)
        cum = np.r_[0, np.cumsum(step)]
        R, _, t = umeyama(e, r)
        res = (R @ e.T).T + t - r
        h, v = np.sqrt((res[:, :2] ** 2).sum(1).mean()), np.sqrt((res[:, 2] ** 2).mean())
        dz = (e[:, 2] - e[0, 2]) - (r[:, 2] - r[0, 2])
        q = [dz[np.searchsorted(cum, f * cum[-1]) - 1] for f in (0.25, 0.5, 0.75, 1.0)]
        A = np.stack([r[:, 2] - r[0, 2], cum / 1000, np.ones_like(cum)], 1)
        x = np.linalg.lstsq(A, dz, rcond=None)[0]
        L = np.linalg.norm(np.diff(e, axis=0), axis=1).sum() / step.sum()
        print(f'{name:8s} length {L:.5f}  ATE horiz {h:.3f} vert {v:.3f}  dz@1/4..1 '
              f'{" ".join(f"{z:+.2f}" for z in q)}  a {x[0]:+.3f} b {x[1]:+.2f} m/km  path {cum[-1]:.0f} m')


if __name__ == '__main__':
    main()
