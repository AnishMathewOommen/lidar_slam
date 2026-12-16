#!/usr/bin/env python3
"""Animated montage of the SLAM map growing in snowfall, rain and sun (illustration only; nothing scored or tuned):
each panel places a drive's scans at the drive's own G22 odometry poses, so the map builds up behind the car while its
track grows (bench_report/data/boreas_2026-11-29/plan.txt).

  p11_boreas_slam_montage_gif.py OUT.gif|OUT.mp4 PANEL [PANEL ...] [--seconds 60] [--every 2] [--size 400x300] [--fps 12]
    PANEL = SEQ:FIRST:LABEL:odometry_tum.txt      (FIRST = index of the first LiDAR file, in time order)

Map: every --every-th scan from FIRST for --seconds, returns between 2.5 and 60 m, each at the pose interpolated at the
file's time (no deskew), 0.3-m voxel means keeping the time each voxel was first seen. Frames every 0.5 s of the drive;
camera 30 m behind the car along its travel and 22 m up, looking 32 deg down; colour = height above the car when the
voxel was first seen. Track white, car red.
"""
import argparse
import concurrent.futures as cf
import re
import sys
from pathlib import Path

import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_stream import get, list_keys  # noqa: E402

BACK, UP, PITCH, FOV, NEAR, FAR = 30.0, 22.0, np.radians(32), np.radians(70), 2.0, 150.0  # defaults; see --camera
CAM = (BACK, UP, PITCH, FAR)


def build(seq, first, tum, seconds, every):
    keys = sorted((k for k in list_keys(f'{seq}/lidar/') if re.search(r'/\d+\.bin$', k)),
                  key=lambda k: int(k.rsplit('/', 1)[1][:-4]))
    t_all = np.array([int(k.rsplit('/', 1)[1][:-4]) * 1e-6 for k in keys])
    t0 = t_all[first]
    sel = [k for k, t in zip(keys[first:], t_all[first:]) if t < t0 + seconds][::every]
    e = np.loadtxt(tum, ndmin=2)
    sl = Slerp(e[:, 0], Rotation.from_quat(e[:, 4:8]))
    sums, first_seen = {}, {}
    with cf.ThreadPoolExecutor(16) as pool:
        for k, data in zip(sel, pool.map(get, sel)):
            ts = int(k.rsplit('/', 1)[1][:-4]) * 1e-6
            if not (e[0, 0] <= ts <= e[-1, 0]):
                continue
            p = np.frombuffer(data[:len(data) - len(data) % 24], np.float32).reshape(-1, 6)[:, :3].astype(np.float64)
            r = np.linalg.norm(p, axis=1)
            p = p[(r > 2.5) & (r < 60)]
            w = p @ sl(ts).as_matrix().T + np.array([np.interp(ts, e[:, 0], e[:, i]) for i in (1, 2, 3)])
            kk = np.floor(w / 0.3).astype(np.int64)
            uk, inv = np.unique(kk, axis=0, return_inverse=True)
            inv = inv.ravel()
            acc = np.zeros((len(uk), 3))
            np.add.at(acc, inv, w)
            cnt = np.bincount(inv)
            for key, s, c in zip(map(tuple, uk), acc, cnt):
                if key in sums:
                    sums[key][0] += s
                    sums[key][1] += c
                else:
                    sums[key] = [s, c]
                    first_seen[key] = ts - t0
    ks = list(sums)
    P = np.array([sums[k][0] / sums[k][1] for k in ks])
    T = np.array([first_seen[k] for k in ks])
    m = (e[:, 0] >= t0) & (e[:, 0] <= t0 + seconds)
    return P, T, e[m], t0


def render(P, col, T, e, t0, tt, W, H):
    BACK, UP, PITCH, FAR = CAM
    te = e[:, 0] - t0
    i = min(int(np.searchsorted(te, tt)), len(e) - 1)
    # direction of travel: over +-3 s, or, standing, the last 3 m actually driven (never the sensor's own axes)
    j0, j1 = int(np.searchsorted(te, tt - 3)), min(int(np.searchsorted(te, tt + 3)), len(e) - 1)
    f = e[j1, 1:3] - e[j0, 1:3]
    if np.linalg.norm(f) < 1.0:
        back = np.linalg.norm(e[: i + 1, 1:3] - e[i, 1:3], axis=1)
        k = np.flatnonzero(back > 3.0)
        f = e[i, 1:3] - e[k[-1], 1:3] if len(k) else np.array([1.0, 0.0])
    f = np.append(f / (np.linalg.norm(f) + 1e-9), 0.0)
    car = e[i, 1:4]
    cam = car - BACK * f + np.array([0, 0, UP])
    right = np.cross(f, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    fwd = np.cos(PITCH) * f - np.sin(PITCH) * np.array([0, 0, 1.0])
    up = np.cross(right, fwd)
    seen = T <= tt
    q = P[seen] - cam
    z = q @ fwd
    ok = (z > NEAR) & (z < FAR)
    q, z, c = q[ok], z[ok], col[seen][ok]
    fl = W / 2 / np.tan(FOV / 2)
    u = (W / 2 + fl * (q @ right) / z).astype(int)
    v = (H / 2 - fl * (q @ up) / z).astype(int)
    ok = (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    u, v, z, c = u[ok], v[ok], z[ok], c[ok]
    o = np.argsort(-z)
    u, v, z, c = u[o], v[o], z[o], c[o]
    img = np.zeros((H, W, 3), np.float32)
    img[:] = (0.03, 0.035, 0.05)
    shade = np.clip(1.1 - z / FAR, 0.3, 1.0)[:, None]
    for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
        s = z < (FAR if (du, dv) == (0, 0) else 1.5 * BACK + UP)
        img[v[s] + dv, u[s] + du] = c[s] * shade[s]
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    tr = e[: i + 1, 1:4] - cam
    zt = tr @ fwd
    k = zt > NEAR
    pts = [(W / 2 + fl * (x @ right) / zz, H / 2 - fl * (x @ up) / zz) for x, zz in zip(tr[k][::3], zt[k][::3])]
    if len(pts) > 1:
        d.line(pts, fill=(255, 255, 255), width=3)
    b = car - cam
    bz = b @ fwd
    bx, by = W / 2 + fl * (b @ right) / bz, H / 2 - fl * (b @ up) / bz
    d.ellipse([bx - 6, by - 6, bx + 6, by + 6], fill=(255, 60, 60), outline=(255, 255, 255), width=2)
    return im


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('panels', nargs='+')
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--every', type=int, default=2)
    ap.add_argument('--size', default='400x300')
    ap.add_argument('--fps', type=float, default=12)
    ap.add_argument('--step-s', type=float, default=0.5)
    ap.add_argument('--png', help='write only the frame at --png-t seconds')
    ap.add_argument('--png-t', type=float, default=40.0)
    ap.add_argument('--camera', default='30,22,32,150', help='BACK,UP,PITCH_DEG,FAR (m, m, deg, m)')
    ap.add_argument('--cache-dir', help='keep each panel\'s map here (npz) between runs')
    a = ap.parse_args()
    global CAM
    b, u, pd, fr = (float(x) for x in a.camera.split(','))
    CAM = (b, u, np.radians(pd), fr)
    W, H = (int(x) for x in a.size.split('x'))
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', max(12, H // 22))
    except OSError:
        font = ImageFont.load_default()
    panels = []
    for spec in a.panels:
        seq, first, label, tum = spec.split(':', 3)
        cache = Path(a.cache_dir) / f'{seq}_{first}_{a.seconds:g}_{a.every}.npz' if a.cache_dir else None
        if cache and cache.exists():
            z = np.load(cache)
            P, T, e, t0 = z['P'], z['T'], z['e'], float(z['t0'])
        else:
            P, T, e, t0 = build(seq, int(first), tum, a.seconds, a.every)
            if cache:
                np.savez(cache, P=P, T=T, e=e, t0=t0)
        rel = P[:, 2] - np.interp(T, e[:, 0] - t0, e[:, 3])
        col = matplotlib.colormaps['turbo'](np.clip((rel + 2.5) / 12.0, 0, 1))[:, :3].astype(np.float32)
        dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(e[:, 1:3], axis=0), axis=1))])
        panels.append((label, P, col, T, e, t0, dist))
        print(seq, len(P), 'voxels', file=sys.stderr, flush=True)
    times = [a.png_t] if a.png else np.arange(0.0, a.seconds, a.step_s)
    frames = []
    for tt in times:
        foot = (font.size + 12) if hasattr(font, 'size') else 22
        row = Image.new('RGB', (W * len(panels) + 4 * (len(panels) - 1), H + foot), (0, 0, 0))
        for n, (label, P, col, T, e, t0, dist) in enumerate(panels):
            im = render(P, col, T, e, t0, tt, W, H)
            d = ImageDraw.Draw(im)
            i = min(int(np.searchsorted(e[:, 0] - t0, tt)), len(e) - 1)
            d.rectangle([0, 0, W, font.size + 10 if hasattr(font, 'size') else 18], fill=(0, 0, 0))
            d.text((8, 5), f'{label}   {dist[i]:4.0f} m', fill=(255, 255, 255), font=font)
            row.paste(im, (n * (W + 4), 0))
        ImageDraw.Draw(row).text((8, H + 6), 'Boreas: LiDAR-inertial odometry (RKO-LIO, G22), map built from its own poses',
                                 fill=(210, 210, 210), font=font)
        frames.append(row)
    if a.png:
        frames[0].save(a.png)
        return
    if a.out.endswith('.mp4'):  # H.264 via the system ffmpeg: full colour, even frame size
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            for n, f in enumerate(frames):
                w, h = f.size
                g = Image.new('RGB', (w + w % 2, h + h % 2), (0, 0, 0))
                g.paste(f, (0, 0))
                g.save(f'{tmp}/{n:05d}.png')
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i', f'{tmp}/%05d.png',
                            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', '-preset', 'slow',
                            '-movflags', '+faststart', a.out], check=True)
        print(len(frames), 'frames')
        return
    pal = [f.convert('P', palette=Image.ADAPTIVE, colors=160) for f in frames]
    pal[0].save(a.out, save_all=True, append_images=pal[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print(len(frames), 'frames')


if __name__ == '__main__':
    main()
