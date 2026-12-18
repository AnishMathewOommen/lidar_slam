#!/usr/bin/env python3
"""Accumulate a stretch of Boreas scans into a map with the odometry poses (deskewed per point), with and without
the returns taken for falling snow, and render both in an oblique view.

  p11_boreas_snow_map.py SEQ odometry_tum.txt OUT.png --first 1950 --count 300 [--pcd-dir DIR] [--jobs 8]

Isolated return: at 2.5..15 m range, alone or with one other point in its 0.5 m voxel within the same scan (as
p11_boreas_scan_stats.py). Transient return: within 30 m of the sensor, in a 0.4 m map voxel that at most 2 of the
accumulated scans hit. Dark return: within 30 m, zero intensity, more than 0.4 m above the road (sensor z > -1.8;
falling snow comes back at zero intensity: 34-56 % of above-road returns at 2.5..15 m on the snowfall drive, 1-8 %
on the clear one). Any of the three is drawn as snow. Points within 2.5 m (the vehicle) are dropped from both maps.
"""
import argparse
import concurrent.futures as cf
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_stream import get, list_keys  # noqa: E402


TRANSIENT_VOXEL, TRANSIENT_SCANS, TRANSIENT_RANGE = 0.4, 2, 30.0
DARK_MIN_Z = -1.8  # sensor frame; the road is at about -2.2 m


def isolated(xyz, r):
    band = (r >= 2.5) & (r < 15.0)
    out = np.zeros(len(xyz), bool)
    key = np.floor(xyz[band] / 0.5).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    out[np.flatnonzero(band)] = cnt[inv.ravel()] <= 2
    return out


def write_pcd(path, xyz, inten):
    data = np.concatenate([xyz.astype(np.float32), inten.astype(np.float32)[:, None]], 1)
    hdr = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
           f'WIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(data)}\nDATA binary\n')
    with open(path, 'wb') as f:
        f.write(hdr.encode())
        f.write(data.tobytes())


def render(ax, xyz, snow, view, title):
    """Oblique orthographic view from the side of the stretch, `el` above the horizon; far points drawn first."""
    yaw, el, center = view
    p = xyz - center
    q = p @ Rotation.from_euler('z', yaw).as_matrix().T  # travel direction along x
    sy = q[:, 1] * np.sin(el) + q[:, 2] * np.cos(el)
    depth = q[:, 1] * np.cos(el) - q[:, 2] * np.sin(el)
    order = np.argsort(depth)[::-1]
    sx, sy, z, s = q[order, 0], sy[order], p[order, 2], snow[order]
    lo, hi = np.percentile(z[~s], [2, 98]) if (~s).any() else (z.min(), z.max())
    zc = np.clip((z - lo) / (hi - lo + 1e-9), 0, 1)
    col = plt.cm.cividis(0.1 + 0.9 * zc)
    col[:, 3] = 0.9
    col[s] = (1.0, 1.0, 1.0, 0.55)
    size = np.where(s, 0.9, 0.08)
    ax.set_facecolor('#06070b')
    ax.scatter(sx, sy, s=size, c=col, lw=0)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color('#222')
    ax.set_title(title, color='w', fontsize=13)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seq')
    ap.add_argument('tum')
    ap.add_argument('out')
    ap.add_argument('--first', type=int, default=1950)
    ap.add_argument('--count', type=int, default=300)
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--label', default='Snowing')
    ap.add_argument('--pcd-dir', default='')
    ap.add_argument('--yaw', type=float, default=None, help='view yaw in deg (default: across the travel direction)')
    ap.add_argument('--elevation', type=float, default=35.0, help='view elevation above the horizon, deg')
    ap.add_argument('--corridor', type=float, default=35.0, help='crop: keep points within this distance (m) of the path')
    a = ap.parse_args()

    keys = sorted(k for k in list_keys(f'{a.seq}/lidar/') if k.endswith('.bin'))[a.first:a.first + a.count]
    e = np.loadtxt(a.tum, ndmin=2)
    slerp = Slerp(e[:, 0], Rotation.from_quat(e[:, 4:8]))

    def work(key):
        p = np.frombuffer(get(key), np.float32).reshape(-1, 6)
        xyz = p[:, :3].astype(np.float64)
        r = np.linalg.norm(xyz, axis=1)
        keep = r >= 2.5
        iso = isolated(xyz, r)[keep]
        xyz, inten = xyz[keep], p[keep, 3]
        t = int(Path(key).stem) * 1e-6 + p[keep, 5].astype(np.float64)
        t = np.clip(t, e[0, 0], e[-1, 0])
        R = slerp(t).as_matrix()
        tr = np.stack([np.interp(t, e[:, 0], e[:, i]) for i in (1, 2, 3)], 1)
        w = np.einsum('nij,nj->ni', R, xyz) + tr
        return w.astype(np.float32), inten, iso, r[keep].astype(np.float32), xyz[:, 2].astype(np.float32)

    with cf.ThreadPoolExecutor(a.jobs) as ex:
        parts = list(ex.map(work, keys))
    xyz = np.concatenate([p[0] for p in parts]).astype(np.float64)
    inten = np.concatenate([p[1] for p in parts])
    iso = np.concatenate([p[2] for p in parts])
    rng_ = np.concatenate([p[3] for p in parts])
    scan = np.concatenate([np.full(len(p[0]), k, np.int32) for k, p in enumerate(parts)])
    # transient: within TRANSIENT_RANGE of the sensor and its map voxel seen by at most TRANSIENT_SCANS scans
    vkey = np.floor(xyz / TRANSIENT_VOXEL).astype(np.int64)
    vkey -= vkey.min(0)
    span = vkey.max(0) + 1
    vid = (vkey[:, 0] * span[1] + vkey[:, 1]) * span[2] + vkey[:, 2]
    pair = np.unique(vid * len(parts) + scan)
    vox, nscan = np.unique(pair // len(parts), return_counts=True)
    transient = (nscan[np.searchsorted(vox, vid)] <= TRANSIENT_SCANS) & (rng_ < TRANSIENT_RANGE)
    zs = np.concatenate([p[4] for p in parts])
    dark = (inten == 0) & (zs > DARK_MIN_Z) & (rng_ < TRANSIENT_RANGE)
    snow = iso | transient | dark
    t0 = int(Path(keys[0]).stem) * 1e-6
    t1 = int(Path(keys[-1]).stem) * 1e-6
    i0, i1 = np.searchsorted(e[:, 0], [t0, t1])
    path = e[i0:i1, 1:4]
    center = path.mean(0)
    d = path[-1] - path[0]
    yaw = np.radians(a.yaw) if a.yaw is not None else -np.arctan2(d[1], d[0])
    from scipy.spatial import cKDTree
    crop = cKDTree(path[:, :2]).query(xyz[:, :2], distance_upper_bound=a.corridor)[0] < a.corridor
    xyz, inten, snow, iso, transient, dark = xyz[crop], inten[crop], snow[crop], iso[crop], transient[crop], dark[crop]
    print(f'{len(keys)} scans, {len(xyz)} points in the crop; isolated in their scan {iso.mean() * 100:.1f} %, '
          f'transient {transient.mean() * 100:.1f} %, dark above ground {dark.mean() * 100:.1f} %, '
          f'any {snow.mean() * 100:.1f} %')

    if a.pcd_dir:
        Path(a.pcd_dir).mkdir(parents=True, exist_ok=True)
        write_pcd(Path(a.pcd_dir) / 'map_raw.pcd', xyz, inten)
        write_pcd(Path(a.pcd_dir) / 'map_isolated_removed.pcd', xyz[~snow], inten[~snow])

    # thin for drawing
    rng = np.random.default_rng(0)
    draw = rng.random(len(xyz)) < min(1.0, 4e6 / len(xyz))
    view = (yaw, np.radians(a.elevation), center)
    fig, axes = plt.subplots(2, 1, figsize=(20, 12), facecolor='#0b0b0f')
    secs = t1 - t0
    render(axes[0], xyz[draw], snow[draw], view,
           f'raw: {len(keys)} scans over {secs:.0f} s, {snow.mean() * 100:.1f} % removed as falling snow (white)')
    keepd = draw & ~snow
    render(axes[1], xyz[keepd], snow[keepd], view, 'after removal: isolated in their scan, seen by <= '
           f'{TRANSIENT_SCANS} scans, or zero intensity above the road (within {TRANSIENT_RANGE:.0f} m)')
    fig.subplots_adjust(left=0.005, right=0.995, bottom=0.05, top=0.95, hspace=0.08)
    fig.text(0.5, 0.015, f'Boreas {a.seq} ({a.label}; CC BY 4.0), 128-beam LiDAR, scans placed with RKO-LIO G22 '
             'odometry (deskewed per point), no reference poses used', color='#bbb', ha='center', fontsize=12)
    fig.savefig(a.out, dpi=120, facecolor=fig.get_facecolor())


if __name__ == '__main__':
    main()
