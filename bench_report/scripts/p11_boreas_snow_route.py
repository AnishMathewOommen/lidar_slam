#!/usr/bin/env python3
"""Where along the route the falling snow is: per sampled scan, the share of above-road returns within 2.5..30 m that
come back at zero intensity (falling snow does; p11_boreas_snow_map.py's dark rule), drawn on the route.

  p11_boreas_snow_route.py OUT.png SEQ:LABEL:lidar_poses.csv [...] [--every 25] [--csv-dir DIR]

The route is drawn from applanix/lidar_poses.csv (positions only, for drawing; nothing is scored).
"""
import argparse
import concurrent.futures as cf
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_stream import get, list_keys  # noqa: E402

ROAD_Z, NEAR, FAR = -1.8, 2.5, 30.0  # sensor frame; the road is at about -2.2 m


def dark_share(raw):
    p = np.frombuffer(raw, np.float32).reshape(-1, 6)
    r = np.linalg.norm(p[:, :3], axis=1)
    above = (p[:, 2] > ROAD_Z) & (r >= NEAR) & (r < FAR)
    return float((p[above, 3] == 0).mean()) if above.any() else float('nan'), int(above.sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('drives', nargs='+')
    ap.add_argument('--every', type=int, default=25)
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--csv-dir', default='')
    a = ap.parse_args()
    fig, axes = plt.subplots(1, len(a.drives), figsize=(7 * len(a.drives), 7.6), facecolor='#0b0b0f')
    axes = np.atleast_1d(axes)
    sc = None
    for ax, spec in zip(axes, a.drives):
        seq, label, poses = spec.split(':')
        ref = np.loadtxt(poses, delimiter=',', skiprows=1)
        keys = sorted(k for k in list_keys(f'{seq}/lidar/') if k.endswith('.bin'))
        idx = list(range(0, len(keys), a.every))
        with cf.ThreadPoolExecutor(a.jobs) as ex:
            res = list(ex.map(lambda i: dark_share(get(keys[i])), idx))
        stamp = np.array([int(Path(keys[i]).stem) for i in idx], np.int64)
        j = np.clip(np.searchsorted(ref[:, 0].astype(np.int64), stamp), 0, len(ref) - 1)
        xy = ref[j, 1:3]
        share = np.array([s for s, _ in res])
        if a.csv_dir:
            Path(a.csv_dir).mkdir(parents=True, exist_ok=True)
            with open(Path(a.csv_dir) / f'{seq}_dark_share.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['frame', 'time_us', 'easting', 'northing', 'dark_share_above_road', 'above_road_points'])
                for k, i in enumerate(idx):
                    w.writerow([i, stamp[k], f'{xy[k, 0]:.2f}', f'{xy[k, 1]:.2f}', f'{share[k]:.4f}', res[k][1]])
        ax.set_facecolor('#06070b')
        ax.plot(ref[:, 1], ref[:, 2], color='#333', lw=4, zorder=1)
        o = np.argsort(share)
        sc = ax.scatter(xy[o, 0], xy[o, 1], c=share[o] * 100, cmap='Blues_r', vmin=0, vmax=60, s=14, lw=0, zorder=2)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color('#222')
        ax.set_title(f'{label}: median {np.nanmedian(share) * 100:.0f} %, 95th pct {np.nanpercentile(share, 95) * 100:.0f} %',
                     color='w', fontsize=13)
        print(f'{seq} {label}: {len(idx)} scans, dark share above road median {np.nanmedian(share):.3f}')
    cb = fig.colorbar(sc, ax=list(axes), orientation='horizontal', fraction=0.04, pad=0.03)
    cb.set_label('share of above-road returns (2.5-30 m) at zero intensity, %  (falling snow returns at zero)', color='#ccc')
    cb.ax.tick_params(colors='#ccc')
    fig.text(0.5, 0.965, 'Boreas Glen Shields loop (CC BY 4.0): where the falling snow is, per scan', color='w',
             ha='center', fontsize=15)
    fig.savefig(a.out, dpi=120, facecolor=fig.get_facecolor())


if __name__ == '__main__':
    main()
