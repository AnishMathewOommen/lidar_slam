#!/usr/bin/env python3
"""Boreas trajectories: reference (applanix/lidar_poses.csv) and the SE(3)-aligned odometry, one panel per run.

  p11_boreas_traj_figure.py OUT.png LABEL=EST_tum.txt,lidar_poses.csv,score.json [...]
"""
import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_score import umeyama  # noqa: E402

COLORS = ['#5fb0ff', '#ff8c1a', '#7bd88f', '#e06cdf']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('panels', nargs='+')
    a = ap.parse_args()
    fig, axes = plt.subplots(1, len(a.panels), figsize=(6.2 * len(a.panels), 6.9), facecolor='#111')
    for k, (ax, spec) in enumerate(zip(np.atleast_1d(axes), a.panels)):
        label, files = spec.split('=', 1)
        est_path, ref_path, score_path = files.split(',')
        e = np.loadtxt(est_path, ndmin=2)
        g = np.loadtxt(ref_path, delimiter=',', skiprows=1, ndmin=2)
        sc = json.load(open(score_path))
        gt = (g[:, 0] - g[0, 0]) * 1e-6
        te = e[:, 0] - g[0, 0] * 1e-6
        inside = (te >= gt[0]) & (te <= gt[-1])
        e, te = e[inside], te[inside]
        P = np.stack([np.interp(te, gt, g[:, i]) for i in (1, 2, 3)], 1)
        R, _, t = umeyama(e[:, 1:4], P)
        E = e[:, 1:4] @ R.T + t
        o = P[0]
        ax.set_facecolor('#111')
        ax.plot(P[:, 0] - o[0], P[:, 1] - o[1], c='#ddd', lw=3.0, alpha=0.5, label='reference (Applanix)')
        ax.plot(E[:, 0] - o[0], E[:, 1] - o[1], c=COLORS[k % 4], lw=1.0, label='RKO-LIO G22, odometry only')
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color('#444')
        speed = sc['path_m'] / sc['duration_s']
        ax.set_title(f"{label}\ndrift {sc['kitti_t_pct']:.2f} % / {sc['kitti_r_deg_per_100m']:.3f} deg per 100 m, "
                     f"ATE {sc['ate_se3']:.1f} m\n{sc['path_m'] / 1000:.2f} km, mean {speed * 3.6:.0f} km/h",
                     color='w', fontsize=11)
        ax.legend(loc='lower left', fontsize=9, facecolor='#222', labelcolor='w', edgecolor='#444')
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.06, top=0.85, wspace=0.03)
    fig.text(0.5, 0.015, 'Boreas (CC BY 4.0), Glen Shields loop, Toronto; frontend only, no loop closure; '
             'drift = KITTI odometry measure over 100-800 m', color='#ccc', ha='center', fontsize=11)
    fig.savefig(a.out, dpi=130, facecolor=fig.get_facecolor())


if __name__ == '__main__':
    main()
