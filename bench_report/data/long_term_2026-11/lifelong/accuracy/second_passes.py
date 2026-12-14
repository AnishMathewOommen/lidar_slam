"""Test stretches for the overlap-gated tracking check: for each NCLT session outside store E's
chain, its passes through the lifelong square (x -180..-30 m, y -585..-435 m) from its 1 Hz
ground-truth positions, as for nclt/fresh_windows.json; the longest pass other than the one in
fresh_windows.json (and not overlapping it), padded by 10 s, at least MIN_SEC long.

  second_passes.py BENCH OUT.json
"""

import json
from pathlib import Path
import sys

import numpy as np

DAYS = ['2012-01-08', '2012-02-04', '2012-02-12', '2012-02-19', '2012-04-29', '2013-01-10',
        '2013-04-05']
BOX = (-180.0, -30.0, -585.0, -435.0)
PAD_SEC = 10
MIN_SEC = 120


def passes(t, xy):
    inside = (xy[:, 0] >= BOX[0]) & (xy[:, 0] <= BOX[1]) & (xy[:, 1] >= BOX[2]) & (xy[:, 1] <= BOX[3])
    edges = np.flatnonzero(np.diff(np.r_[0, inside.astype(int), 0]))
    return [(t[a] - PAD_SEC, t[b - 1] + PAD_SEC) for a, b in zip(edges[::2], edges[1::2])]


def main() -> int:
    bench, out = Path(sys.argv[1]), sys.argv[2]
    used = json.loads((bench / 'fresh_windows.json').read_text())
    result = {}
    for day in DAYS:
        gt = np.load(bench / 'gt' / f'{day}.npy')
        t = gt[:, 0] * 1e-6
        keep = np.r_[True, np.diff(np.floor(t)) > 0]  # 1 Hz
        t, xy = t[keep], gt[keep, 1:3]
        a, b = (u * 1e-6 for u in used[day]['utime']) if used.get(day) else (np.inf, -np.inf)
        free = [(s, e) for s, e in passes(t, xy) if e < a or s > b]
        free = [(s, e) for s, e in free if e - s >= MIN_SEC]
        if free:
            s, e = max(free, key=lambda p: p[1] - p[0])
            result[day] = {'utime': [int(s * 1e6), int(e * 1e6)], 'seconds': int(e - s)}
        else:
            result[day] = None
        print(day, result[day], flush=True)
    Path(out).write_text(json.dumps(result, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
