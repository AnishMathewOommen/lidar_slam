#!/usr/bin/env python3
"""Horizontal accuracy of a Pohang Canal run against its GNSS-RTK (bench_report/data/pohang_2026-12-02/plan.txt).

  p14_pohang_score.py EST_tum.txt SEQ --json OUT.json [--every 1]

Reference: navigation/gps.txt, fixes with quality 4 (RTK fixed; the paper: 0.01 m + 1 ppm) only; latitude/longitude
to a local east-north plane (WGS84 ellipsoid, tangent at the first fix; under 1 mm off over the 3-km site). gps.txt
has no height, so the score is horizontal. The antenna is at T_ahrs_gps (calibration/extrinsics.json "gps"); the
estimate (LiDAR poses) is moved to it: p_ant = T_world_lidar * inv(T_ahrs_lidar) * t_ahrs_gps.
Matching: each RTK fix to the estimate interpolated at its time (fixes outside the estimate's span are dropped).
  ate2d_m          RMSE after the best 2D rigid fit (rotation about the vertical + translation) of the whole run
  drift2d_pct      mean over segments of 100, 200, ..., 800 m of reference path (every fix a start) of the horizontal
                   end-point error, after aligning the start of the segment (position and heading of the estimate's
                   first 10 m to the reference's), / segment length; as KITTI's translation error, in the plane
  drift2d_<L>m_pct the same for one length
  path_m, fixes_used, coverage (estimate span / reference span)
--frames: only the fixes before the LiDAR goes blind (at sea the scans hold 0..400 points once the boat's own returns
  are dropped): the first 60-s window, in 10-s steps from the start, whose scans average < 1000 points (frame_stats.csv
  of the run, i.e. after the self box). Decided by the LiDAR alone.
--after-blind (with --frames): the part after the sea instead: from the first 60-s window after the blind time that
  averages >= 1000 points again to the last scan, aligned on its own (a reset may jump the position);
  after_blind_pose_coverage = share of those scans with an estimated pose within 0.2 s. --settle S starts it S seconds
  later (the first scans after the sea are sparse and may reset the local map again).
"""
import argparse
import io
import json
import sys
import zipfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p14_pohang_stream import BUCKET, calib, get  # noqa: E402

A_WGS, F_WGS = 6378137.0, 1 / 298.257223563


def enu(lat, lon, lat0, lon0):
    e2 = F_WGS * (2 - F_WGS)
    p0 = np.radians(lat0)
    N = A_WGS / np.sqrt(1 - e2 * np.sin(p0) ** 2)
    M = A_WGS * (1 - e2) / (1 - e2 * np.sin(p0) ** 2) ** 1.5
    return np.stack([np.radians(lon - lon0) * N * np.cos(p0), np.radians(lat - lat0) * M], 1)


def fit2d(A, B):
    """R (2x2), t with R A + t ~ B."""
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, mb - R @ ma


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('est')
    ap.add_argument('seq')
    ap.add_argument('--json')
    ap.add_argument('--gps-cache', help='a local navigation/gps.txt instead of fetching it')
    ap.add_argument('--frames', help='frame_stats.csv of the run: score only up to the first LiDAR-blind minute')
    ap.add_argument('--settle', type=float, default=0.0, help='with --after-blind: drop this many seconds after the LiDAR sees again')
    ap.add_argument('--after-blind', action='store_true',
                    help='with --frames: score the part after the LiDAR sees again instead (see the docstring)')
    a = ap.parse_args()
    if a.gps_cache:
        text = open(a.gps_cache).read()
    else:
        nav = zipfile.ZipFile(io.BytesIO(get(f'{BUCKET}/{a.seq}/navigation.zip')))
        text = nav.read('navigation/gps.txt').decode()
    rows = [r.split('\t') for r in text.strip().splitlines()]
    t = np.array([float(r[0]) for r in rows])
    lat = np.array([float(r[2]) * (1 if r[3] == 'N' else -1) for r in rows])
    lon = np.array([float(r[4]) * (1 if r[5] == 'E' else -1) for r in rows])
    q = np.array([int(r[7]) for r in rows])
    ok = q == 4
    t, ref = t[ok], enu(lat[ok], lon[ok], lat[ok][0], lon[ok][0])
    e = np.loadtxt(a.est, ndmin=2)
    zc = zipfile.ZipFile(io.BytesIO(get(f'{BUCKET}/{a.seq}/calibration.zip')))
    ex = json.loads(zc.read('calibration/extrinsics.json'))
    T_al = calib(a.seq)
    t_lg = (np.linalg.inv(T_al) @ np.append(ex['gps']['translation'], 1.0))[:3]
    ant = e[:, 1:4] + Rotation.from_quat(e[:, 4:8]).apply(t_lg)
    span = (t >= e[0, 0]) & (t <= e[-1, 0])
    blind_s = None
    if a.frames:  # the LiDAR alone decides: the first 60-s window (from the start, 10-s steps) averaging < 1000 points
        f = np.loadtxt(a.frames, delimiter=',', skiprows=1, ndmin=2)
        tf = f[:, 0] * 1e-6
        for s0 in np.arange(tf[0], tf[-1] - 60, 10.0):
            m = (tf >= s0) & (tf < s0 + 60)
            if f[m, 1].mean() < 1000:
                blind_s = float(s0)
                break
        regain_s = None
        if blind_s is not None:  # the first 60-s window after it averaging >= 1000 points again
            for s0 in np.arange(blind_s, tf[-1] - 60, 10.0):
                m = (tf >= s0) & (tf < s0 + 60)
                if f[m, 1].mean() >= 1000:
                    regain_s = float(s0)
                    break
        if a.after_blind:
            if regain_s is None:
                sys.exit('no LiDAR-blind part followed by a seeing part')
            span = (t >= regain_s + a.settle) & (t <= tf[-1])
            dense = tf >= regain_s + a.settle
            has = np.zeros(dense.sum(), bool)
            if len(e):
                k = np.searchsorted(e[:, 0], tf[dense])
                near = np.minimum(np.abs(e[np.clip(k, 0, len(e) - 1), 0] - tf[dense]),
                                  np.abs(e[np.clip(k - 1, 0, len(e) - 1), 0] - tf[dense]))
                has = near < 0.2
            after_cov = float(has.mean()) if len(has) else 0.0
            span &= (t >= e[0, 0]) & (t <= e[-1, 0])
        elif blind_s is not None:
            span &= t < blind_s
    t, ref = t[span], ref[span]
    est = np.stack([np.interp(t, e[:, 0], ant[:, i]) for i in (0, 1)], 1)
    R, tt = fit2d(est, ref)
    err = est @ R.T + tt - ref
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(ref, axis=0), axis=1))])
    if len(t) < 10:
        out = {'est': a.est, 'seq': a.seq, 'after_blind': a.after_blind, 'fixes_used': int(len(t)),
               'after_blind_pose_coverage': after_cov if a.after_blind else None}
        print(json.dumps(out, indent=1))
        if a.json:
            open(a.json, 'w').write(json.dumps(out, indent=1) + '\n')
        return
    out = {'est': a.est, 'seq': a.seq, 'blind_from_s': None if blind_s is None else blind_s - e[0, 0], 'fixes_used': int(len(t)),
           'after_blind': a.after_blind, 'settle_s': a.settle, 'after_blind_pose_coverage': after_cov if a.after_blind else None, 'path_m': float(dist[-1]),
           'coverage': float((e[-1, 0] - e[0, 0]) / (t[-1] - t[0] + 1e-9)) if len(t) > 1 else 0.0,
           'ate2d_m': float(np.sqrt((err ** 2).sum(1).mean())), 'ate2d_max_m': float(np.linalg.norm(err, axis=1).max())}
    allp = []
    for L in range(100, 900, 100):
        errs = []
        for i in range(0, len(t), 5):
            j = np.searchsorted(dist, dist[i] + L)
            if j >= len(t):
                break
            k = np.searchsorted(dist, dist[i] + 10.0)
            if k >= j:
                continue
            vr, ve = ref[k] - ref[i], est[k] - est[i]
            yaw = np.arctan2(vr[1], vr[0]) - np.arctan2(ve[1], ve[0])
            c, s = np.cos(yaw), np.sin(yaw)
            de = np.array([[c, -s], [s, c]]) @ (est[j] - est[i])
            errs.append(np.linalg.norm(de - (ref[j] - ref[i])) / (dist[j] - dist[i]) * 100)
        out[f'drift2d_{L}m_pct'] = float(np.mean(errs)) if errs else None
        allp += errs
    out['drift2d_pct'] = float(np.mean(allp)) if allp else None
    text = json.dumps(out, indent=1)
    print(text)
    if a.json:
        open(a.json, 'w').write(text + '\n')


if __name__ == '__main__':
    main()
