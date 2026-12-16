#!/usr/bin/env python3
"""Score a Boreas odometry (TUM, the LiDAR's pose; p11_boreas_stream.py) against applanix/lidar_poses.csv.

usage: p11_boreas_score.py EST_tum.txt lidar_poses.csv [--json OUT]
  ate_se3     RMSE of position after an SE(3) Umeyama fit (no scale), reference interpolated linearly in time to the
              estimate's stamps (lidar_poses.csv is at the file-name time, the middle of each revolution, 10 Hz)
  sim3_scale  diagnostic: the scale of a Sim(3) fit
  kitti_t_pct, kitti_r_deg_per_100m  KITTI odometry metric (segments of 100..800 m by reference path length, every
              10th frame as a start): mean translational error in % and rotational error in deg / 100 m; the Boreas
              odometry leaderboard's measure (it uses SE(3) poses, here from lidar_poses.csv's yaw-pitch-roll)
  coverage    estimate stamps inside the reference span / all estimate stamps
"""
import argparse
import json

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def ypr_to_R(yaw, pitch, roll):
    # pyboreas yawPitchRollToRot: C1(roll) C2(pitch) C3(yaw) with principal (passive) rotations; used as C_enu_sensor
    # (checked on boreas-2021-01-26-11-22 against the odometry's relative rotations: 0.35 deg per 5 s; its transpose
    # and the other Euler orders and signs give 1.1 deg or more)
    def c1(a):
        return np.array([[1, 0, 0], [0, np.cos(a), np.sin(a)], [0, -np.sin(a), np.cos(a)]])

    def c2(a):
        return np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])

    def c3(a):
        return np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])
    return c1(roll) @ c2(pitch) @ c3(yaw)


def umeyama(E, P, scale=False):
    me, mp = E.mean(0), P.mean(0)
    X, Y = E - me, P - mp
    U, S, Vt = np.linalg.svd(X.T @ Y / len(E))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    s = (S * np.diag(D)).sum() / (X ** 2).sum(1).mean() if scale else 1.0
    return R, s, mp - s * R @ me


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('est')
    ap.add_argument('ref')
    ap.add_argument('--json')
    a = ap.parse_args()
    e = np.loadtxt(a.est, ndmin=2)
    g = np.loadtxt(a.ref, delimiter=',', skiprows=1, ndmin=2)
    gt = (g[:, 0] - g[0, 0]) * 1e-6
    te = e[:, 0] - g[0, 0] * 1e-6
    inside = (te >= gt[0]) & (te <= gt[-1])
    e, te = e[inside], te[inside]
    P = np.stack([np.interp(te, gt, g[:, i]) for i in (1, 2, 3)], 1)
    E = e[:, 1:4]
    R, _, t = umeyama(E, P)
    ate = float(np.sqrt(((P - (E @ R.T + t)) ** 2).sum(1).mean()))
    Rs, s, ts = umeyama(E, P, scale=True)
    ate_sim3 = float(np.sqrt(((P - (s * E @ Rs.T + ts)) ** 2).sum(1).mean()))
    # KITTI metric on SE(3) poses at the estimate stamps
    rots = Rotation.from_matrix(np.stack([ypr_to_R(r[9], r[8], r[7]) for r in g]))
    Rg = Slerp(gt, rots)(te).as_matrix()
    Re = Rotation.from_quat(e[:, 4:8]).as_matrix()
    n = len(te)
    Tg = np.tile(np.eye(4), (n, 1, 1)); Tg[:, :3, :3] = Rg; Tg[:, :3, 3] = P
    Te = np.tile(np.eye(4), (n, 1, 1)); Te[:, :3, :3] = Re; Te[:, :3, 3] = E
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    terr, rerr = [], []
    for L in range(100, 900, 100):
        for i in range(0, n, 10):
            j = np.searchsorted(dist, dist[i] + L)
            if j >= n:
                break
            dg = np.linalg.inv(Tg[i]) @ Tg[j]
            de = np.linalg.inv(Te[i]) @ Te[j]
            err = np.linalg.inv(de) @ dg
            terr.append(np.linalg.norm(err[:3, 3]) / L)
            rerr.append(np.arccos(np.clip((np.trace(err[:3, :3]) - 1) / 2, -1, 1)) / L)
    out = {'est': a.est, 'poses': int(n), 'coverage': float(inside.mean()), 'path_m': float(dist[-1]),
           'duration_s': float(te[-1] - te[0]), 'ate_se3': ate, 'sim3_scale': float(s), 'ate_sim3': ate_sim3,
           'kitti_t_pct': float(np.mean(terr) * 100) if terr else None,
           'kitti_r_deg_per_100m': float(np.degrees(np.mean(rerr)) * 100) if rerr else None, 'segments': len(terr)}
    text = json.dumps(out, indent=1)
    print(text)
    if a.json:
        open(a.json, 'w').write(text + '\n')


if __name__ == '__main__':
    main()
