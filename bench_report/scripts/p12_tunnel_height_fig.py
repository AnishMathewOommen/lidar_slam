#!/usr/bin/env python3
"""Height through the tunnel, reference vs configurations (bench_report/data/boreas_rt_tunnel_2026-12-02/plan.txt).

  p12_tunnel_height_fig.py OUT.png WORK SEQ:TITLE [SEQ:TITLE ...] --tags G22t G22t_T1

WORK holds runs/<seq>/<tag>/front/odometry_tum.txt, runs/<seq>/<tag>/tunnel.json and gt/<seq>/lidar_poses.csv.
Each panel: height change vs reference path distance, every curve zeroed at the tunnel window's start; the tunnel
(from tunnel.json) shaded.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

COL = {'ref': '#222222', 'G22t': '#d1495b', 'G22t_T1': '#2e86ab'}
LAB = {'ref': 'reference (GNSS/INS)', 'G22t': 'G22t', 'G22t_T1': 'T1'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('work')
    ap.add_argument('panels', nargs='+')
    ap.add_argument('--tags', nargs='+', default=['G22t', 'G22t_T1'])
    a = ap.parse_args()
    W = Path(a.work)
    fig, axes = plt.subplots(1, len(a.panels), figsize=(5.2 * len(a.panels), 4.2), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, p in zip(axes, a.panels):
        seq, title = p.split(':', 1)
        g = np.loadtxt(W / 'gt' / seq / 'lidar_poses.csv', delimiter=',', skiprows=1, ndmin=2)
        gt, P = g[:, 0] * 1e-6, g[:, 1:4]
        dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
        tj = json.load(open(W / 'runs' / seq / a.tags[0] / 'tunnel.json'))
        t_in, t_out = (gt[0] + s for s in tj['tunnel_time_s'])
        d_in, d_out = np.interp([t_in, t_out], gt, dist)
        d0 = d_in - 50
        z0 = np.interp(d0, dist, P[:, 2])
        ax.axvspan(d_in, d_out, color='#bbbbbb', alpha=0.35, lw=0)
        ax.text((d_in + d_out) / 2, 0.97, 'tunnel', transform=ax.get_xaxis_transform(), ha='center', va='top',
                fontsize=9, color='#555555')
        ax.plot(dist, P[:, 2] - z0, color=COL['ref'], lw=2.2, label=LAB['ref'])
        for tag in a.tags:
            e = np.loadtxt(W / 'runs' / seq / tag / 'front' / 'odometry_tum.txt', ndmin=2)
            keep = (e[:, 0] >= gt[0]) & (e[:, 0] <= gt[-1])
            e = e[keep]
            de = np.interp(e[:, 0], gt, dist)
            ze = e[:, 3] - np.interp(d0, de, e[:, 3])
            h = json.load(open(W / 'runs' / seq / tag / 'tunnel.json'))['height_err_m']
            ax.plot(de, ze, color=COL.get(tag), lw=1.6, label=f'{LAB.get(tag, tag)} ({h:+.1f} m)')
        ax.set_xlim(d0 - 100, d_out + 250)
        ax.set_title(title, fontsize=11)
        ax.set_xlabel('distance along drive [m]')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='lower left')
    axes[0].set_ylabel('height change from window start [m]')
    axes[0].set_ylim(-60, 40)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130)


if __name__ == '__main__':
    main()
