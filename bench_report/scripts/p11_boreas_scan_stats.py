#!/usr/bin/env python3
"""Per-scan clutter statistics of a Boreas sequence, sampled from S3 (no bag on disk).

For every N-th LiDAR frame: point count, points at 2.5..15 m range that sit alone in their 0.5 m voxel (or with one
other point: falling snow and rain drops are isolated returns), points at 2.5..15 m in total, and the median intensity
of the isolated ones. Optionally saves frames (by index) as .npy for figures.

  p11_boreas_scan_stats.py SEQ OUT.csv [--every 50] [--save-frames 1000,5000 --save-dir DIR] [--jobs 8]
"""

import argparse
import concurrent.futures as cf
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_stream import get, list_keys  # noqa: E402

VOXEL = 0.5
NEAR, FAR = 2.5, 15.0


def stats(raw):
    p = np.frombuffer(raw, np.float32).reshape(-1, 6)  # x y z intensity ring t
    xyz = p[:, :3].astype(np.float64)
    r = np.linalg.norm(xyz, axis=1)
    band = (r >= NEAR) & (r < FAR)
    q = xyz[band]
    if len(q) == 0:
        return len(p), 0, 0, float('nan')
    key = np.floor(q / VOXEL).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    iso = cnt[inv.ravel()] <= 2
    inten = p[:, 3][band][iso]
    return len(p), int(band.sum()), int(iso.sum()), float(np.median(inten)) if len(inten) else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seq')
    ap.add_argument('out')
    ap.add_argument('--every', type=int, default=50)
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--save-frames', default='')
    ap.add_argument('--save-dir', default='')
    a = ap.parse_args()
    keys = sorted(k for k in list_keys(f'{a.seq}/lidar/') if k.endswith('.bin'))
    idx = list(range(0, len(keys), a.every))
    save = {int(s) for s in a.save_frames.split(',') if s}

    def work(i):
        raw = get(keys[i])
        if i in save and a.save_dir:
            Path(a.save_dir).mkdir(parents=True, exist_ok=True)
            np.save(Path(a.save_dir) / f'{a.seq}_{i:05d}.npy', np.frombuffer(raw, np.float32).reshape(-1, 6))
        return (i, int(Path(keys[i]).stem)) + stats(raw)

    with cf.ThreadPoolExecutor(a.jobs) as ex, open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['frame', 'time_us', 'points', 'band_points', 'isolated_points', 'isolated_median_intensity'])
        for row in ex.map(work, idx):
            w.writerow(row)
    print(f'{a.seq}: {len(idx)} frames -> {a.out}')


if __name__ == '__main__':
    main()
