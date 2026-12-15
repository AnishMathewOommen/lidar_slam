#!/usr/bin/env python3
"""Top view of saved Boreas frames (p11_boreas_scan_stats.py --save-frames), side by side.
Isolated returns (alone or with one other point in their 0.5 m voxel, 2.5..15 m range) are drawn in orange.

  p11_boreas_bev_figure.py OUT.png LABEL=FRAME.npy [LABEL=FRAME.npy ...] [--half 25]
"""
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def isolated(xyz):
    r = np.linalg.norm(xyz, axis=1)
    band = (r >= 2.5) & (r < 15.0)
    out = np.zeros(len(xyz), bool)
    key = np.floor(xyz[band] / 0.5).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    out[np.flatnonzero(band)] = cnt[inv.ravel()] <= 2
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('panels', nargs='+')
    ap.add_argument('--half', type=float, default=25.0)
    a = ap.parse_args()
    fig, axes = plt.subplots(1, len(a.panels), figsize=(6.2 * len(a.panels), 6.9), facecolor='#111')
    for ax, spec in zip(np.atleast_1d(axes), a.panels):
        label, path = spec.split('=', 1)
        p = np.load(path)
        xyz = p[:, :3].astype(np.float64)
        iso = isolated(xyz)
        ax.set_facecolor('#111')
        ax.scatter(xyz[~iso, 0], xyz[~iso, 1], s=0.15, c='#9ab', lw=0)
        ax.scatter(xyz[iso, 0], xyz[iso, 1], s=1.2, c='#ff8c1a', lw=0)
        ax.set_xlim(-a.half, a.half)
        ax.set_ylim(-a.half, a.half)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(f'{label}\nisolated returns 2.5-15 m: {int(iso.sum())}', color='w', fontsize=12)
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.06, top=0.89, wspace=0.03)
    fig.text(0.5, 0.015, f'Boreas (CC BY 4.0), one 128-beam scan each, top view {2 * a.half:.0f} m square; '
             'orange = isolated returns', color='#ccc', ha='center', fontsize=11)
    fig.savefig(a.out, dpi=130, facecolor=fig.get_facecolor())


if __name__ == '__main__':
    main()
