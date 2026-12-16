#!/usr/bin/env python3
"""Drift through a tunnel (bench_report/data/boreas_rt_tunnel_2026-12-02/plan.txt).

  p12_tunnel_score.py EST_tum.txt lidar_poses.csv frame_stats.csv [--json OUT] [--enclosed 10] [--margin 50]

The tunnel is found from the LiDAR alone: the longest run of scans whose median range (frame_stats.csv,
p11_boreas_stream.py), median-filtered over 11 scans, is below --enclosed m. The tunnel window runs from --margin m
of reference path before its first scan to --margin m after its last, so both ends are in the open (GNSS) where the
reference is good. Over a window from pose i to pose j:
  drift_pct   |translation of inv(dEst) dRef| / reference path length, x 100 (one KITTI segment)
  along_pct   that error along the reference's direction of travel over the window (signed: + = the estimate came
              out short), cross_pct horizontal across it, vertical_pct
  height_err_m  world-frame height change across the window, estimate minus reference (the estimate's frame is
              gravity-aligned); horiz_err_m  horizontal end-point error after a yaw-only alignment over the 30 m of
              reference path before the window (added 2026-12-02 after the development drives; plan.txt)
Open windows: every 10th pose as a start, the same reference path length as the tunnel window, wholly outside it.
Reported: the tunnel window's numbers, the open windows' median drift, the ratio, and the tunnel's length.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import median_filter
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p11_boreas_score import ypr_to_R  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('est')
    ap.add_argument('ref')
    ap.add_argument('frames')
    ap.add_argument('--json')
    ap.add_argument('--enclosed', type=float, default=10.0)
    ap.add_argument('--margin', type=float, default=50.0)
    a = ap.parse_args()
    e = np.loadtxt(a.est, ndmin=2)
    g = np.loadtxt(a.ref, delimiter=',', skiprows=1, ndmin=2)
    f = np.loadtxt(a.frames, delimiter=',', skiprows=1, ndmin=2)
    gt = g[:, 0] * 1e-6
    te = e[:, 0]
    keep = (te >= gt[0]) & (te <= gt[-1])
    e, te = e[keep], te[keep]
    P = np.stack([np.interp(te, gt, g[:, i]) for i in (1, 2, 3)], 1)
    Rg = Slerp(gt, Rotation.from_matrix(np.stack([ypr_to_R(r[9], r[8], r[7]) for r in g])))(te).as_matrix()
    Re = Rotation.from_quat(e[:, 4:8]).as_matrix()
    n = len(te)
    Tg = np.tile(np.eye(4), (n, 1, 1)); Tg[:, :3, :3] = Rg; Tg[:, :3, 3] = P
    Te = np.tile(np.eye(4), (n, 1, 1)); Te[:, :3, :3] = Re; Te[:, :3, 3] = e[:, 1:4]
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])

    mr = median_filter(f[:, 2], size=11, mode='nearest')
    enc = mr < a.enclosed
    best, cur, start = (0, 0, 0), 0, 0
    for k, v in enumerate(np.append(enc, False)):
        if v:
            if cur == 0:
                start = k
            cur += 1
        else:
            if cur > best[0]:
                best = (cur, start, k - 1)
            cur = 0
    if best[0] == 0:
        sys.exit('no enclosed stretch found')
    t_in, t_out = f[best[1], 0] * 1e-6, f[best[2], 0] * 1e-6
    k_in, k_out = np.searchsorted(te, t_in), min(np.searchsorted(te, t_out), n - 1)
    i = np.searchsorted(dist, dist[k_in] - a.margin) if dist[k_in] >= a.margin else 0
    j = min(np.searchsorted(dist, dist[k_out] + a.margin), n - 1)
    L = dist[j] - dist[i]

    def window(i, j):
        err = np.linalg.inv(np.linalg.inv(Te[i]) @ Te[j]) @ (np.linalg.inv(Tg[i]) @ Tg[j])
        dref = (np.linalg.inv(Tg[i]) @ Tg[j])[:3, 3]
        # error vector in the start frame of the reference: dRef_t - dEst_t (approximately err's translation)
        dvec = dref - (np.linalg.inv(Te[i]) @ Te[j])[:3, 3]
        Lw = dist[j] - dist[i]
        u = dref / (np.linalg.norm(dref) + 1e-9)
        up = np.array([0, 0, 1.0])
        h = np.cross(up, u); h /= (np.linalg.norm(h) + 1e-9)
        return (np.linalg.norm(err[:3, 3]) / Lw * 100, float(dvec @ u) / Lw * 100, float(dvec @ h) / Lw * 100,
                float(dvec[2]) / Lw * 100)

    tun = window(i, j)
    a0 = np.searchsorted(dist, dist[i] - 30) if dist[i] > 30 else 0
    vr, ve = P[i] - P[a0], Te[i][:3, 3] - Te[a0][:3, 3]
    yaw = np.arctan2(vr[1], vr[0]) - np.arctan2(ve[1], ve[0])
    de = Rotation.from_euler('z', yaw).as_matrix() @ (Te[j][:3, 3] - Te[i][:3, 3])
    dr = P[j] - P[i]
    opens = []
    for s in range(0, n, 10):
        k = np.searchsorted(dist, dist[s] + L)
        if k >= n:
            break
        if k < i or s > j:
            opens.append(window(s, k)[0])
    med = float(np.median(opens)) if opens else None
    out = {'est': a.est, 'tunnel_scans': int(best[0]), 'tunnel_length_m': float(dist[k_out] - dist[k_in]),
           'tunnel_time_s': [float(t_in - gt[0]), float(t_out - gt[0])], 'window_m': float(L),
           'tunnel_drift_pct': tun[0], 'tunnel_along_pct': tun[1], 'tunnel_cross_pct': tun[2],
           'tunnel_vertical_pct': tun[3], 'height_err_m': float(de[2] - dr[2]),
           'horiz_err_m': float(np.linalg.norm((de - dr)[:2])), 'open_windows': len(opens), 'open_median_drift_pct': med,
           'ratio': tun[0] / med if med else None}
    text = json.dumps(out, indent=1)
    print(text)
    if a.json:
        open(a.json, 'w').write(text + '\n')


if __name__ == '__main__':
    main()
