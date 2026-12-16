#!/usr/bin/env python3
"""Animated montage of single Boreas scans at the same place in snowfall, rain and sun, plus the snowfall scan with
the falling snow taken out (illustration only; nothing is scored or tuned here).

  p11_boreas_montage_gif.py OUT.gif PANEL [PANEL ...] [--count 100] [--step 2] [--size 640x360] [--fps 10]
    PANEL = SEQ:FIRST:LABEL:odometry_tum.txt[:filtered]

Each panel draws one scan per GIF frame (files FIRST, FIRST+step, ...) in a chase-camera perspective: 12 m behind the
LiDAR along its direction of travel (from the drive's own odometry), 6 m up, looking 18 deg down. Points are coloured
by height; the returns taken for falling snow are drawn white: dark (zero intensity, > 0.4 m above the road, within
30 m) or isolated in their scan (2.5..15 m, <= 2 points in a 0.5 m voxel), as p11_boreas_snow_map.py. A ':filtered'
panel leaves them out. The vehicle (< 2.5 m) is dropped.
"""
import argparse
import concurrent.futures as cf
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_snow_map import DARK_MIN_Z, isolated  # noqa: E402
from p11_boreas_stream import get, list_keys  # noqa: E402

BACK, UP, PITCH, FOV = 12.0, 6.0, np.radians(18), np.radians(75)


def travel_dir(tum, n0, n1):
    """Mean direction of travel in the LiDAR frame over poses n0..n1 (poses are one per scan)."""
    d = np.loadtxt(tum)
    p, q = d[:, 1:4], d[:, 4:8]
    v = np.zeros(3)
    for i in range(max(n0, 0), min(n1, len(d) - 5)):
        v += Rotation.from_quat(q[i]).inv().apply(p[i + 5] - p[i])
    v[2] = 0
    return v / np.linalg.norm(v)


def project(xyz, fwd, W, H):
    left = np.cross([0, 0, 1], fwd)
    cam = -BACK * fwd + np.array([0, 0, UP])
    zc = np.cos(PITCH) * fwd - np.sin(PITCH) * np.array([0, 0, 1])   # optical axis
    yc = -(np.sin(PITCH) * fwd + np.cos(PITCH) * np.array([0, 0, 1]))  # image down
    xc = -left                                                        # image right
    p = xyz - cam
    d = p @ zc
    ok = d > 1.0
    f = W / 2 / np.tan(FOV / 2)
    u = W / 2 + f * (p[ok] @ xc) / d[ok]
    v = H / 2 + f * (p[ok] @ yc) / d[ok]
    return ok, u, v, d[ok]


def render(raw, fwd, filtered, W, H):
    p = np.frombuffer(raw, np.float32).reshape(-1, 6)
    xyz, inten = p[:, :3].astype(np.float64), p[:, 3]
    r = np.linalg.norm(xyz, axis=1)
    keep = (r >= 2.5) & (r < 60)
    xyz, inten, r = xyz[keep], inten[keep], r[keep]
    snow = isolated(xyz, r) | ((inten == 0) & (xyz[:, 2] > DARK_MIN_Z) & (r < 30))
    share = snow[r < 30].mean()
    if filtered:
        xyz, snow = xyz[~snow], snow[~snow]
    ok, u, v, d = project(xyz, fwd, W, H)
    z, s = xyz[ok, 2], snow[ok]
    order = np.argsort(d)[::-1]
    u, v, z, s = u[order], v[order], z[order], s[order]
    col = plt.cm.viridis(0.3 + 0.7 * np.clip((z + 2.4) / 7.0, 0, 1))
    col[:, 3] = 0.95
    col[s] = (1.0, 1.0, 1.0, 0.7)
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_facecolor('#05060a')
    fig.patch.set_facecolor('#05060a')
    ax.scatter(u, v, s=np.where(s, 1.0, 0.45), c=col, lw=0)
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis('off')
    fig.canvas.draw()
    img = Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
    plt.close(fig)
    return img, share


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('panels', nargs='+')
    ap.add_argument('--count', type=int, default=100)
    ap.add_argument('--step', type=int, default=2)
    ap.add_argument('--size', default='640x360')
    ap.add_argument('--fps', type=float, default=10)
    ap.add_argument('--jobs', type=int, default=8)
    a = ap.parse_args()
    W, H = map(int, a.size.split('x'))
    cols = 2 if len(a.panels) > 1 else 1
    rows = (len(a.panels) + cols - 1) // cols
    font = ImageFont.load_default(size=20) if hasattr(ImageFont, 'load_default') else None
    frames_per = len(range(0, a.count, a.step))
    panels = []
    for spec in a.panels:
        seq, first, label, tum, *flag = spec.split(':')
        first = int(first)
        keys = sorted((k for k in list_keys(f'{seq}/lidar/') if re.search(r'/\d+\.bin$', k)),
                      key=lambda k: int(k.rsplit('/', 1)[1][:-4]))[first:first + a.count:a.step]
        fwd = travel_dir(tum, first, first + a.count)
        with cf.ThreadPoolExecutor(a.jobs) as pool:
            out = list(pool.map(lambda k: render(get(k), fwd, bool(flag), W, H), keys))
        panels.append((label, out))
        print(seq, label, 'snow share (< 30 m) median %.1f %%' % (100 * np.median([s for _, s in out])), flush=True)
    gif = []
    for i in range(frames_per):
        canvas = Image.new('RGB', (W * cols, H * rows), '#05060a')
        for j, (label, out) in enumerate(panels):
            img = out[min(i, len(out) - 1)][0].copy()
            dr = ImageDraw.Draw(img)
            dr.text((14, 10), label, fill='white', font=font)
            canvas.paste(img, ((j % cols) * W, (j // cols) * H))
        dr = ImageDraw.Draw(canvas)
        for c in range(1, cols):
            dr.line([(c * W, 0), (c * W, H * rows)], fill='#30323a', width=2)
        for r_ in range(1, rows):
            dr.line([(0, r_ * H), (W * cols, r_ * H)], fill='#30323a', width=2)
        gif.append(canvas.quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE))
    gif[0].save(a.out, save_all=True, append_images=gif[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print('wrote', a.out, len(gif), 'frames')


if __name__ == '__main__':
    main()
