#!/usr/bin/env python3
"""Floor plan of the mine: the reference cloud in its own colours next to the run maps coloured by their distance to
the reference (bench_report/data/mine_2026-12-02/plan.txt). A horizontal slice (0.3..1.8 m above the reference floor
level) is drawn from above, so the walls read as a plan.

  p13_mine_fig.py OUT.png REF_rgb_sample.npz MAP.npz:TITLE [MAP.npz:TITLE ...] [--traj REFTRAJ.txt]
"""
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('ref')
    ap.add_argument('maps', nargs='+')
    ap.add_argument('--traj')
    ap.add_argument('--vmax', type=float, default=0.3)
    a = ap.parse_args()
    z = np.load(a.ref)
    rp, rc = z['p'].astype(np.float64), z['c'].astype(np.float64) / 65535.0
    floor = np.percentile(rp[:, 2], 2)
    band = lambda p: (p[:, 2] > floor + 0.3) & (p[:, 2] < floor + 1.8)  # noqa: E731
    k = band(rp)
    maps = [(np.load(m.split(':', 1)[0]), m.split(':', 1)[1]) for m in a.maps]
    allp = np.concatenate([m['p'][band(m['p'])] for m, _ in maps])
    lo, hi = np.percentile(allp[:, :2], 0.5, axis=0) - 2, np.percentile(allp[:, :2], 99.5, axis=0) + 2
    n = 1 + len(maps)
    fig, axes = plt.subplots(1, n, figsize=(6.0 * n, 6.0 * (hi[1] - lo[1]) / (hi[0] - lo[0]) + 0.8), facecolor='black')
    ax = axes[0]
    rgb = np.clip(rc[k] * 1.6, 0, 1)
    ax.scatter(rp[k, 0], rp[k, 1], s=0.15, c=rgb, linewidths=0)
    ax.set_title('Riegl VZ-400i reference', color='white', fontsize=12)
    if a.traj:
        t = np.loadtxt(a.traj)
        ax.plot(t[:, 1], t[:, 2], color='#ffcc00', lw=1.2)
    for ax, (m, title) in zip(axes[1:], maps):
        p, r = m['p'], m['res']
        kk = band(p)
        order = np.argsort(r[kk])
        sc = ax.scatter(p[kk][order, 0], p[kk][order, 1], s=0.25, c=r[kk][order], cmap='inferno_r', vmin=0,
                        vmax=a.vmax, linewidths=0)
        ax.set_title(title, color='white', fontsize=12)
    for ax in axes:
        ax.set_facecolor('black')
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
    axes[0].plot([lo[0] + 1, lo[0] + 6], [lo[1] + 1, lo[1] + 1], color='white', lw=2)
    axes[0].text(lo[0] + 3.5, lo[1] + 1.4, '5 m', color='white', ha='center', fontsize=9)
    cb = fig.colorbar(sc, ax=axes[1:].tolist(), fraction=0.025, pad=0.01)
    cb.set_label('distance to reference [m]', color='white')
    cb.ax.yaxis.set_tick_params(color='white', labelcolor='white')
    fig.savefig(a.out, dpi=150, facecolor='black', bbox_inches='tight')


if __name__ == '__main__':
    main()
