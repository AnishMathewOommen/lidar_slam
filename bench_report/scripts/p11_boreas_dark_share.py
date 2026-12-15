#!/usr/bin/env python3
"""Falling-snow measure per drive, for choosing drives before any odometry or reference is read: the zero-intensity
share of above-road returns at 2.5..30 m (p11_boreas_snow_route.py's measure), on every Nth LiDAR file.

  p11_boreas_dark_share.py OUT.csv SEQ [SEQ ...] [--every 50] [--jobs 16]

Writes one row per drive: sequence, files sampled, median, 95th percentile, share of sampled scans above 20 %.
Reads lidar/*.bin only (no applanix file).
"""
import argparse
import concurrent.futures as cf
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_snow_route import dark_share  # noqa: E402
from p11_boreas_stream import get, list_keys  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('seqs', nargs='+')
    ap.add_argument('--every', type=int, default=50)
    ap.add_argument('--jobs', type=int, default=16)
    a = ap.parse_args()
    with open(a.out, 'w') as f, cf.ThreadPoolExecutor(a.jobs) as pool:
        f.write('sequence,files_sampled,median,p95,share_above_20pct\n')
        for seq in a.seqs:
            keys = sorted((k for k in list_keys(f'{seq}/lidar/') if re.search(r'/\d+\.bin$', k)),
                          key=lambda k: int(k.rsplit('/', 1)[1][:-4]))[::a.every]
            v = np.array([s for s, _ in pool.map(lambda k: dark_share(get(k)), keys)])
            v = v[~np.isnan(v)]
            row = f'{seq},{len(v)},{np.median(v):.4f},{np.percentile(v, 95):.4f},{(v > 0.2).mean():.3f}'
            print(row, flush=True)
            f.write(row + '\n')


if __name__ == '__main__':
    main()
