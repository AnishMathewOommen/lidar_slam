#!/usr/bin/env python3
"""A montage video of the SLAM map growing in different environments (illustration only; nothing scored or tuned).
Each panel places one drive's LiDAR scans at that drive's own odometry poses (the runs of the bench_report records),
so the map builds up behind the vehicle while its track grows. Panels run at their own speed so that every window
fills the same video length.

  p15_env_montage.py OUT.mp4|OUT.gif PANELS.json [--cache-dir DIR] [--size 600x400] [--cols 3] [--frames 600] [--fps 30]
  p15_env_montage.py - PANELS.json --png OUT.png --png-f 0.6      (one frame at that fraction of the video)

PANELS.json: a list of {"label", "kind", "tum", "start_s", "seconds", "camera": [back, up, pitch_deg, far],
  "colour": [lo, hi] (height above the vehicle, m), "ceiling": m above the vehicle cut away (optional), ...}, kind:
  boreas  "seq": Boreas or Boreas-RT sequence (s3 boreas bucket, CC BY 4.0); scans at the poses (base = the LiDAR)
  fomo    "drive": FoMo deployment/trajectory (s3 fomo-dataset, CC BY 4.0), RoboSense; base_link poses, LiDAR at
          base_link rotated 180 deg about z ("lidar2base" quat xyzw + xyz overrides)
  mine    "bag": SubSurfaceGeoRobo ROS 1 bag (PANGAEA, CC BY 4.0); base = the LiDAR (p13_mine_stream.scan_points)
  pohang  "map": p14_pohang_flythrough_gif.py map npz (voxels with first-seen time) of the run "tum" (CC BY-NC 4.0)
Map: every "every"-th scan (default 2) of the window, returns between "min_r" and "max_r", each at the pose interpolated
at the scan time (no deskew), "voxel"-m voxel means (default 0.3) keeping the time first seen.
"""
import argparse
import concurrent.futures as cf
import json
import re
import sys
from pathlib import Path

import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))

FOV, NEAR = np.radians(70), 1.0


class Acc:
    """Voxel means with first-seen times, reduced per scan and once at the end (vectorised)."""

    def __init__(self, voxel):
        self.v, self.keys, self.sums, self.cnts, self.ts = voxel, [], [], [], []

    def add(self, w, t):
        k = np.floor(w / self.v).astype(np.int64)
        code = ((k[:, 0] + 2**20) << 42) | ((k[:, 1] + 2**20) << 21) | (k[:, 2] + 2**20)
        u, inv = np.unique(code, return_inverse=True)
        s = np.zeros((len(u), 3))
        np.add.at(s, inv.ravel(), w)
        self.keys.append(u)
        self.sums.append(s)
        self.cnts.append(np.bincount(inv.ravel()))
        self.ts.append(np.full(len(u), t))

    def result(self):
        code = np.concatenate(self.keys)
        u, inv = np.unique(code, return_inverse=True)
        inv = inv.ravel()
        s = np.zeros((len(u), 3))
        np.add.at(s, inv, np.concatenate(self.sums))
        c = np.bincount(inv, weights=np.concatenate(self.cnts))
        t = np.full(len(u), np.inf)
        np.minimum.at(t, inv, np.concatenate(self.ts))
        return s / c[:, None], t


def poses(tum):
    e = np.loadtxt(tum, ndmin=2)
    return e, Slerp(e[:, 0], Rotation.from_quat(e[:, 4:8]))


def place(e, sl, ts, p):
    return p @ sl(ts).as_matrix().T + np.array([np.interp(ts, e[:, 0], e[:, i]) for i in (1, 2, 3)])


def window(e, start_s, seconds):
    t0 = e[0, 0] + start_s
    return t0, (e[:, 0] >= t0) & (e[:, 0] <= t0 + seconds)


def ranged(p, lo, hi):
    r = np.linalg.norm(p, axis=1)
    return p[(r > lo) & (r < hi)]


def build_boreas(c, acc):
    from p11_boreas_stream import get, list_keys
    e, sl = poses(c['tum'])
    t0, _ = window(e, c['start_s'], c['seconds'])
    keys = sorted((k for k in list_keys(f"{c['seq']}/lidar/") if re.search(r'/\d+\.bin$', k)),
                  key=lambda k: int(k.rsplit('/', 1)[1][:-4]))
    ts = np.array([int(k.rsplit('/', 1)[1][:-4]) * 1e-6 for k in keys])
    sel = [(k, t) for k, t in zip(keys, ts) if t0 <= t < t0 + c['seconds'] and e[0, 0] <= t <= e[-1, 0]]
    sel = sel[::c.get('every', 2)]
    with cf.ThreadPoolExecutor(16) as pool:
        for (k, t), data in zip(sel, pool.map(lambda kt: get(kt[0]), sel)):
            p = np.frombuffer(data[:len(data) - len(data) % 24], np.float32).reshape(-1, 6)[:, :3].astype(np.float64)
            acc.add(place(e, sl, t, ranged(p, c.get('min_r', 2.5), c.get('max_r', 60))), t - t0)
    return e, t0


def build_fomo(c, acc):
    from p10_fomo_stream_to_ros2 import get, list_keys
    e, sl = poses(c['tum'])
    t0, _ = window(e, c['start_s'], c['seconds'])
    q = c.get('lidar2base', [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0])
    R_bl, t_bl = Rotation.from_quat(q[:4]).as_matrix(), np.array(q[4:])
    prefix = f"data/{c['drive']}/robosense/"
    keys = sorted((k for k in list_keys(prefix) if re.search(r'/\d+\.bin$', k)), key=lambda k: int(k.rsplit('/', 1)[1][:-4]))
    ts = np.array([int(k.rsplit('/', 1)[1][:-4]) * 1e-6 for k in keys])
    sel = [(k, t) for k, t in zip(keys, ts) if t0 <= t < t0 + c['seconds'] and e[0, 0] <= t <= e[-1, 0]]
    sel = sel[::c.get('every', 2)]
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('i', '<f4'), ('ring', '<u2'), ('t', '<i8')])
    with cf.ThreadPoolExecutor(16) as pool:
        for (k, t), data in zip(sel, pool.map(lambda kt: get(kt[0]), sel)):
            r = np.frombuffer(data[:len(data) - len(data) % 26], dt)
            p = np.stack([r['x'], r['y'], r['z']], 1).astype(np.float64)
            p = ranged(p[np.isfinite(p).all(1)], c.get('min_r', 1.5), c.get('max_r', 50))
            acc.add(place(e, sl, t, p @ R_bl.T + t_bl), t - t0)
    return e, t0


def build_mine(c, acc):
    from p13_mine_stream import LIDAR, ros1_store, scan_points
    from rosbags.rosbag1 import Reader
    e, sl = poses(c['tum'])
    t0, _ = window(e, c['start_s'], c['seconds'])
    n = 0
    with Reader(c['bag']) as r:
        st = ros1_store(r)
        for cn, _, raw in r.messages(connections=[x for x in r.connections if x.topic == LIDAR]):
            us, o = scan_points(st.deserialize_ros1(raw, cn.msgtype))
            t = us * 1e-6
            if not (t0 <= t < t0 + c['seconds'] and e[0, 0] <= t <= e[-1, 0]):
                continue
            n += 1
            if n % c.get('every', 2):
                continue
            p = np.stack([o['x'], o['y'], o['z']], 1).astype(np.float64)
            acc.add(place(e, sl, t, ranged(p, c.get('min_r', 0.4), c.get('max_r', 30))), t - t0)
    return e, t0


def build_pohang(c):
    e, _ = poses(c['tum'])
    z = np.load(c['map'])
    t0 = e[0, 0] + c['start_s']
    T = z['t'].astype(np.float64) - c['start_s']
    keep = T < c['seconds']
    return z['p'][keep].astype(np.float64), np.maximum(T[keep], 0.0), e, t0


def build(c, cache):
    if cache and cache.exists():
        z = np.load(cache)
        return z['P'], z['T'], z['e'], float(z['t0'])
    if c['kind'] == 'pohang':
        P, T, e, t0 = build_pohang(c)
    else:
        acc = Acc(c.get('voxel', 0.3))
        e, t0 = {'boreas': build_boreas, 'fomo': build_fomo, 'mine': build_mine}[c['kind']](c, acc)
        P, T = acc.result()
    m = (e[:, 0] >= t0 - 5) & (e[:, 0] <= t0 + c['seconds'])
    e = e[m]
    if cache:
        np.savez(cache, P=P, T=T, e=e, t0=t0)
    return P, T, e, t0


def render(pan, tt, W, H):
    P, col, T, e, t0, rel, c = pan
    back, up_m, pitch_deg, far = c['camera']
    pitch = np.radians(pitch_deg)
    te = e[:, 0] - t0
    i = min(max(int(np.searchsorted(te, tt)), 0), len(e) - 1)
    j0, j1 = int(np.searchsorted(te, tt - 4)), min(int(np.searchsorted(te, tt + 4)), len(e) - 1)
    f = e[j1, 1:3] - e[j0, 1:3]
    if np.linalg.norm(f) < 0.3:
        d = np.linalg.norm(e[: i + 1, 1:3] - e[i, 1:3], axis=1)
        k = np.flatnonzero(d > 1.0)
        f = e[i, 1:3] - e[k[-1], 1:3] if len(k) else np.array([1.0, 0.0])
    f = np.append(f / (np.linalg.norm(f) + 1e-9), 0.0)
    car = e[i, 1:4]
    cam = car - back * f + np.array([0, 0, up_m])
    right = np.cross(f, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    fwd = np.cos(pitch) * f - np.sin(pitch) * np.array([0, 0, 1.0])
    upv = np.cross(right, fwd)
    seen = T <= tt
    if 'ceiling' in c:
        seen &= rel < c['ceiling']
    q = P[seen] - cam
    z = q @ fwd
    ok = (z > NEAR) & (z < far)
    q, z, cc = q[ok], z[ok], col[seen][ok]
    fl = W / 2 / np.tan(FOV / 2)
    u = (W / 2 + fl * (q @ right) / z).astype(int)
    v = (H / 2 - fl * (q @ upv) / z).astype(int)
    ok = (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    u, v, z, cc = u[ok], v[ok], z[ok], cc[ok]
    o = np.argsort(-z)
    u, v, z, cc = u[o], v[o], z[o], cc[o]
    img = np.zeros((H, W, 3), np.float32)
    img[:] = (0.03, 0.035, 0.05)
    shade = np.clip(1.1 - z / far, 0.3, 1.0)[:, None]
    near2 = 1.4 * np.hypot(back, up_m)
    for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
        s = z < (far if (du, dv) == (0, 0) else near2)
        img[v[s] + dv, u[s] + du] = cc[s] * shade[s]
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    tr = e[: i + 1, 1:4] - cam
    zt = tr @ fwd
    k = zt > NEAR
    step = max(1, int(k.sum() // 400))
    pts = [(W / 2 + fl * (x @ right) / zz, H / 2 - fl * (x @ upv) / zz) for x, zz in zip(tr[k][::step], zt[k][::step])]
    if len(pts) > 1:
        d.line(pts, fill=(255, 255, 255), width=3)
    b = car - cam
    bz = b @ fwd
    if bz > NEAR:
        bx, by = W / 2 + fl * (b @ right) / bz, H / 2 - fl * (b @ upv) / bz
        d.ellipse([bx - 6, by - 6, bx + 6, by + 6], fill=(255, 60, 60), outline=(255, 255, 255), width=2)
    return im, i


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('panels')
    ap.add_argument('--cache-dir')
    ap.add_argument('--size', default='600x400')
    ap.add_argument('--cols', type=int, default=3)
    ap.add_argument('--frames', type=int, default=600)
    ap.add_argument('--fps', type=float, default=30)
    ap.add_argument('--png')
    ap.add_argument('--png-f', type=float, default=0.6)
    a = ap.parse_args()
    W, H = (int(x) for x in a.size.split('x'))
    cfg = json.load(open(a.panels))
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', max(12, H // 20))
        small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', max(11, H // 28))
    except OSError:
        font = small = ImageFont.load_default()
    pans = []
    for c in cfg:
        cache = Path(a.cache_dir) / (re.sub(r'\W+', '_', c['label']) + '.npz') if a.cache_dir else None
        P, T, e, t0 = build(c, cache)
        rel = P[:, 2] - np.interp(T, e[:, 0] - t0, e[:, 3])
        lo, hi = c.get('colour', [-2.5, 9.5])
        col = matplotlib.colormaps['turbo'](np.clip((rel - lo) / (hi - lo), 0, 1))[:, :3].astype(np.float32)
        dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(e[:, 1:3], axis=0), axis=1))])
        pans.append(((P, col, T, e, t0, rel, c), dist))
        print(c['label'], len(P), 'voxels', file=sys.stderr, flush=True)
    rows = (len(pans) + a.cols - 1) // a.cols
    foot = font.size + 14 if hasattr(font, 'size') else 24
    fracs = [a.png_f] if a.png else np.arange(a.frames) / a.frames
    frames = []
    for fr in fracs:
        canvas = Image.new('RGB', (a.cols * W + 4 * (a.cols - 1), rows * H + 4 * (rows - 1) + foot), (0, 0, 0))
        for n, (pan, dist) in enumerate(pans):
            c = pan[6]
            im, i = render(pan, fr * c['seconds'], W, H)
            d = ImageDraw.Draw(im)
            d.rectangle([0, 0, W, (font.size if hasattr(font, 'size') else 12) + 12], fill=(0, 0, 0))
            d.text((10, 5), c['label'], fill=(255, 255, 255), font=font)
            info = f"{dist[min(i, len(dist) - 1)] - dist[0]:.0f} m   x{c['seconds'] / (a.frames / a.fps):.0f}"
            d.text((W - 10, 7), info, fill=(200, 200, 200), font=small, anchor='ra')
            canvas.paste(im, ((n % a.cols) * (W + 4), (n // a.cols) * (H + 4)))
        ImageDraw.Draw(canvas).text(
            (10, rows * H + 4 * (rows - 1) + 6),
            'LiDAR-inertial odometry (RKO-LIO): each map is built from the run\'s own poses. Data: FoMo, Boreas, '
            'SubSurfaceGeoRobo (CC BY 4.0), Pohang Canal (CC BY-NC 4.0)', fill=(200, 200, 200), font=small)
        frames.append(canvas)
        if len(frames) % 100 == 0:
            print(len(frames), 'frames', file=sys.stderr, flush=True)
    if a.png:
        frames[0].save(a.png)
        return
    if a.out.endswith('.mp4'):
        import subprocess
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            for n, f in enumerate(frames):
                w, h = f.size
                g = Image.new('RGB', (w + w % 2, h + h % 2), (0, 0, 0))
                g.paste(f, (0, 0))
                g.save(f'{tmp}/{n:05d}.png')
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(a.fps), '-i', f'{tmp}/%05d.png',
                            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '28', '-preset', 'slow',
                            '-movflags', '+faststart', a.out], check=True)
    else:
        pal = [f.convert('P', palette=Image.ADAPTIVE, colors=160) for f in frames]
        pal[0].save(a.out, save_all=True, append_images=pal[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print(len(frames), 'frames')


if __name__ == '__main__':
    main()
