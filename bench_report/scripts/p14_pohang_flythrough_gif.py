#!/usr/bin/env python3
"""Fly-through GIF of a Pohang Canal run (bench_report/data/pohang_2026-12-02/plan.txt): the front LiDAR's scans placed
by the run's own poses (odometry only, no GNSS), shown growing behind a chase camera that follows the boat.

  p14_pohang_flythrough_gif.py map  SEQ EST_tum.txt MAP.npz [--every 5] [--until-s S] [--voxel 0.3]
  p14_pohang_flythrough_gif.py gif  MAP.npz EST_tum.txt OUT.gif [--step-s 4] [--until-s S] [--frame N --png OUT.png]

map: every --every-th scan (self box applied, as the run), each point at the pose of its scan (the estimate interpolated
  at the scan's stamp; no deskew: illustration only), --voxel m voxel means, each voxel keeping the time it was first
  seen. The dataset is CC BY-NC 4.0: the map and the GIF are derived data for evaluation, not redistributed raw data.
gif: frames every --step-s s of the run; the map as seen so far, coloured by height above the boat when first seen; the boat's track in white.
"""
import argparse
import concurrent.futures as cf
import sys
import zipfile
from pathlib import Path

import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p14_pohang_stream import BUCKET, SELF_BOX, HTTPRange, member_bytes, scan_points  # noqa: E402

W, H = 640, 360
BACK, UP, PITCH, FOV, NEAR, FAR = 40.0, 22.0, np.radians(22), np.radians(70), 2.0, 260.0


def build_map(a):
    e = np.loadtxt(a.est, ndmin=2)
    sl = Slerp(e[:, 0], Rotation.from_quat(e[:, 4:8]))
    url = f'{BUCKET}/{a.seq}/lidar/lidar_front.zip'
    z = zipfile.ZipFile(HTTPRange(url))
    infos = sorted((i for i in z.infolist() if i.filename.endswith('.bin')), key=lambda i: int(Path(i.filename).stem))
    t = np.array([int(Path(i.filename).stem) * 1e-9 for i in infos])
    keep = (t >= e[0, 0]) & (t <= e[-1, 0])
    if a.until_s:
        keep &= t < e[0, 0] + a.until_s
    sel = [i for i, k in zip(infos, keep) if k][::a.every]
    first = {}
    sums = {}
    with cf.ThreadPoolExecutor(16) as pool:
        for n, (info, data) in enumerate(zip(sel, pool.map(lambda i: member_bytes(url, i), sel))):
            ts = int(Path(info.filename).stem) * 1e-9
            o = scan_points(data, SELF_BOX)
            p = np.stack([o['x'], o['y'], o['z']], 1).astype(np.float64)
            p = p[np.linalg.norm(p, axis=1) < 150]
            R = sl(ts).as_matrix()
            pos = np.array([np.interp(ts, e[:, 0], e[:, i]) for i in (1, 2, 3)])
            w = p @ R.T + pos
            k = np.floor(w / a.voxel).astype(np.int64)
            keys, inv = np.unique(k, axis=0, return_inverse=True)
            inv = inv.ravel()
            acc = np.zeros((len(keys), 3))
            np.add.at(acc, inv, w)
            cnt = np.bincount(inv)
            for kk, s, c in zip(map(tuple, keys), acc, cnt):
                if kk in sums:
                    sums[kk][0] += s
                    sums[kk][1] += c
                else:
                    sums[kk] = [s, c]
                    first[kk] = ts - e[0, 0]
            if n % 200 == 0:
                print(f'{n}/{len(sel)} scans, {len(sums)} voxels', file=sys.stderr, flush=True)
    keys = list(sums)
    P = np.array([sums[k][0] / sums[k][1] for k in keys], np.float32)
    T = np.array([first[k] for k in keys], np.float32)
    np.savez_compressed(a.out, p=P, t=T)
    print(len(P), 'voxels')


def render_gif(a):
    m = np.load(a.map)
    P, T = m['p'].astype(np.float64), m['t']
    e = np.loadtxt(a.est, ndmin=2)
    te = e[:, 0] - e[0, 0]
    end = min(te[-1], a.until_s or te[-1], float(T.max()))
    # height above the boat when the voxel was first seen: the run's height drifts (37 m on pohang05), so an absolute
    # height colour would follow the drift instead of the scene
    rel = P[:, 2] - np.interp(T, te, e[:, 3])
    zlo, zhi = np.percentile(rel, [2, 98])
    col = matplotlib.colormaps['turbo'](np.clip((rel - zlo) / (zhi - zlo), 0, 1))[:, :3].astype(np.float32)
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(e[:, 1:3], axis=0), axis=1))])
    font = ImageFont.load_default()
    times = np.arange(20.0, end, a.step_s)
    if a.frame is not None:
        times = times[[a.frame]]
    frames = []
    for tt in times:
        i = int(np.searchsorted(te, tt))
        j0, j1 = int(np.searchsorted(te, tt - 8)), min(int(np.searchsorted(te, tt + 8)), len(e) - 1)
        f = e[j1, 1:3] - e[j0, 1:3]
        f = np.append(f / (np.linalg.norm(f) + 1e-9), 0.0)
        boat = e[i, 1:4]
        cam = boat - BACK * f + np.array([0, 0, UP])
        right = np.cross(f, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        fwd = np.cos(PITCH) * f - np.sin(PITCH) * np.array([0, 0, 1.0])
        up = np.cross(right, fwd)
        seen = T <= tt
        q = P[seen] - cam
        zc = q @ fwd
        ok = (zc > NEAR) & (zc < FAR)
        q, zc, c = q[ok], zc[ok], col[seen][ok]
        fl = W / 2 / np.tan(FOV / 2)
        u = (W / 2 + fl * (q @ right) / zc).astype(int)
        v = (H / 2 - fl * (q @ up) / zc).astype(int)
        ok = (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
        u, v, zc, c = u[ok], v[ok], zc[ok], c[ok]
        order = np.argsort(-zc)
        u, v, zc, c = u[order], v[order], zc[order], c[order]
        img = np.zeros((H, W, 3), np.float32)
        img[:] = (0.02, 0.03, 0.06)
        shade = np.clip(1.15 - zc / FAR, 0.25, 1.0)[:, None]
        for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
            sel = zc < (FAR if (du, dv) == (0, 0) else 90.0)
            img[v[sel] + dv, u[sel] + du] = c[sel] * shade[sel]
        im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))
        d = ImageDraw.Draw(im)
        # track so far
        tr = e[: i + 1: 5, 1:4] - cam
        zt = tr @ fwd
        okt = zt > NEAR
        pts = [(W / 2 + fl * (x @ right) / zz, H / 2 - fl * (x @ up) / zz) for x, zz in zip(tr[okt], zt[okt])]
        if len(pts) > 1:
            d.line(pts, fill=(255, 255, 255), width=2)
        bq = boat - cam
        bz = bq @ fwd
        if bz > NEAR:
            bx, by = W / 2 + fl * (bq @ right) / bz, H / 2 - fl * (bq @ up) / bz
            d.ellipse([bx - 5, by - 5, bx + 5, by + 5], fill=(255, 60, 60), outline=(255, 255, 255))
        d.rectangle([0, 0, W, 18], fill=(0, 0, 0))
        d.text((6, 4), 'Pohang Canal, night (pohang05): LiDAR-inertial odometry only, map coloured by height above the boat',
               fill=(255, 255, 255), font=font)
        d.rectangle([0, H - 18, W, H], fill=(0, 0, 0))
        d.text((6, H - 14), f't {tt:5.0f} s   travelled {dist[i] / 1000:4.2f} km   RTK check: 0.39 % drift (canal + port)',
               fill=(220, 220, 220), font=font)
        frames.append(im)
    if a.png:
        frames[0].save(a.png)
        return
    pal = [im.convert('P', palette=Image.ADAPTIVE, colors=128) for im in frames]
    pal[0].save(a.out, save_all=True, append_images=pal[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print(len(frames), 'frames')


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('map')
    m.add_argument('seq')
    m.add_argument('est')
    m.add_argument('out')
    m.add_argument('--every', type=int, default=5)
    m.add_argument('--until-s', type=float)
    m.add_argument('--voxel', type=float, default=0.3)
    g = sub.add_parser('gif')
    g.add_argument('map')
    g.add_argument('est')
    g.add_argument('out')
    g.add_argument('--step-s', type=float, default=4.0)
    g.add_argument('--until-s', type=float)
    g.add_argument('--fps', type=float, default=12)
    g.add_argument('--frame', type=int)
    g.add_argument('--png')
    a = ap.parse_args()
    build_map(a) if a.cmd == 'map' else render_gif(a)


if __name__ == '__main__':
    main()
