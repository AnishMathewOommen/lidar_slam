#!/usr/bin/env python3
"""Fly-through GIF of the mine (bench_report/data/mine_2026-12-02/plan.txt): a camera following the robot's path
(the reference trajectory of p13_mine_score.py) through the Riegl reference cloud lit by a headlamp (Lambert on its normals), next to the run's
map coloured by its distance to the reference, both from the same camera.

  p13_mine_flythrough_gif.py OUT.gif REF_cache.npz MAP.npz REFTRAJ.txt [--step 0.4] [--frame N --png OUT.png]
"""
import argparse

import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BACK, UP, PITCH, FOV, NEAR, FAR = 1.8, 0.35, np.radians(8), np.radians(95), 0.9, 30.0
W, H = 480, 300


def smooth_path(p, step):
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    s = np.arange(0, d[-1], step)
    q = np.stack([np.interp(s, d, p[:, i]) for i in range(3)], 1)
    k = np.ones(9) / 9
    qs = np.stack([np.convolve(np.pad(q[:, i], 4, mode='edge'), k, mode='valid') for i in range(3)], 1)
    return qs


def camera(path, i, look=6):
    j = min(i + look, len(path) - 1)
    i0 = max(i - look, 0)
    f = path[j] - path[i0]
    f[2] = 0
    f /= np.linalg.norm(f) + 1e-9
    pos = path[i] - BACK * f + np.array([0, 0, UP])
    right = np.cross(f, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    fwd = np.cos(PITCH) * f - np.sin(PITCH) * np.array([0, 0, 1.0])
    up = np.cross(right, fwd)
    return pos, fwd, right, up


def render(xyz, rgb, cam, nrm=None):
    pos, fwd, right, up = cam
    q = xyz - pos
    z = q @ fwd
    m = (z > NEAR) & (z < FAR)
    q, z = q[m], z[m]
    if nrm is None:
        c = rgb[m]
    else:  # headlamp: a warm light at the camera, Lambert on the reference's normals
        dirn = q / np.linalg.norm(q, axis=1, keepdims=True)
        lam = np.abs(np.einsum('ij,ij->i', dirn, nrm[m]))
        c = rgb * (0.12 + 0.88 * lam[:, None] ** 0.8)
    f = W / 2 / np.tan(FOV / 2)
    u = (W / 2 + f * (q @ right) / z).astype(int)
    v = (H / 2 - f * (q @ up) / z).astype(int)
    ok = (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    u, v, z, c = u[ok], v[ok], z[ok], c[ok]
    order = np.argsort(-z)  # far first, near overwrites
    u, v, z, c = u[order], v[order], z[order], c[order]
    img = np.zeros((H, W, 3), np.float32)
    dimg = np.full((H, W), FAR, np.float32)
    for du, dv, zmax in ((0, 0, FAR), (1, 0, 8.0), (0, 1, 8.0), (1, 1, 8.0), (-1, 0, 2.5), (0, -1, 2.5), (-1, -1, 2.5)):
        sel = z < zmax  # nearer points as larger splats
        uu, vv = np.clip(u[sel] + du, 0, W - 1), np.clip(v[sel] + dv, 0, H - 1)
        img[vv, uu] = c[sel]
        dimg[vv, uu] = z[sel]
    img *= np.clip(1.0 - dimg / FAR, 0.15, 1.0)[..., None] ** 1.5
    return (np.clip(img, 0, 1) * 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('ref')
    ap.add_argument('map')
    ap.add_argument('traj')
    ap.add_argument('--step', type=float, default=0.4)
    ap.add_argument('--fps', type=float, default=12)
    ap.add_argument('--frame', type=int)
    ap.add_argument('--png')
    ap.add_argument('--vmax', type=float, default=0.3)
    ap.add_argument('--title', default='G22t (tactical gyro)')
    a = ap.parse_args()
    z = np.load(a.ref)  # the 3 cm cache of p13_mine_score.py (voxel means and normals)
    rp, rn = z['p'].astype(np.float64), z['n'].astype(np.float64)
    rc = np.array([1.0, 0.86, 0.66], np.float32)  # warm lamp
    m = np.load(a.map)
    mp = m['p'].astype(np.float64)
    mc = matplotlib.colormaps['inferno_r'](np.clip(m['res'] / a.vmax, 0, 1))[:, :3].astype(np.float32)
    path = smooth_path(np.loadtxt(a.traj)[:, 1:4], a.step)
    total = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    font = ImageFont.load_default()
    frames = [a.frame] if a.frame is not None else range(len(path))
    out = []
    for i in frames:
        cam = camera(path, i)
        L, R = render(rp, rc, cam, rn), render(mp, mc, cam)
        im = Image.fromarray(np.concatenate([L, np.zeros((H, 4, 3), np.uint8), R], 1))
        d = ImageDraw.Draw(im)
        d.rectangle([0, 0, 2 * W + 4, 20], fill=(0, 0, 0))
        d.rectangle([0, H - 22, 2 * W + 4, H], fill=(0, 0, 0))
        d.text((8, 6), 'Riegl VZ-400i reference', fill=(255, 255, 255), font=font)
        d.text((W + 12, 6), f'{a.title}: distance to reference', fill=(255, 255, 255), font=font)
        d.text((8, H - 16), f'Freiberg silver mine  {total[i]:5.1f} m', fill=(220, 220, 220), font=font)
        # colour bar
        x0, y0 = W + 4 + W - 130, H - 18
        for k in range(110):
            col = tuple(int(255 * x) for x in matplotlib.colormaps['inferno_r'](k / 109)[:3])
            d.line([(x0 + k, y0), (x0 + k, y0 + 6)], fill=col)
        d.text((x0 - 4, y0 - 12), '0', fill=(220, 220, 220), font=font)
        d.text((x0 + 96, y0 - 12), f'{int(a.vmax * 100)} cm', fill=(220, 220, 220), font=font)
        out.append(im)
    if a.png:
        out[0].save(a.png)
        return
    pal = [im.convert('P', palette=Image.ADAPTIVE, colors=96) for im in out]
    pal[0].save(a.out, save_all=True, append_images=pal[1:], duration=int(1000 / a.fps), loop=0, optimize=True)
    print(len(out), 'frames')


if __name__ == '__main__':
    main()
