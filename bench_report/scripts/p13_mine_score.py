#!/usr/bin/env python3
"""Score an odometry run on a SubSurfaceGeoRobo bag against the Riegl VZ-400i reference cloud
(bench_report/data/mine_2026-12-02/plan.txt).

  p13_mine_score.py BAG EST_tum.txt REF_cache.npz --json OUT.json [--map OUT_map.npz] [--every 5]
  p13_mine_score.py --cache 3D_point_cloud_GT.las REF_cache.npz        (once: 3 cm voxel means + normals)

Map: every scan of the bag (p13_mine_stream.scan_points, min_range 0.4 m as the run), each point placed by the estimate
  interpolated at its own time (the estimate's deskew), 5 cm voxel means.
Alignment (the reference's frame is unknown to the run; both are gravity-aligned): yaw searched every 2 deg, for each
  yaw the horizontal offset by FFT correlation of 10 cm wall-occupancy images (points 0.3..2.5 m above the floor
  level of each cloud), the height by the median floor offset; then point-to-plane ICP (6 DOF) of the whole map,
  correspondences within 0.5 -> 0.1 m. One rigid transform for the whole run: a drifting estimate cannot fit
  everywhere.
Map numbers (after that alignment): distance from each map voxel to the reference (nearest reference voxel mean,
  point-to-plane where its normal is defined): mean (truncated at 0.5 m), median, p95, share within 5 cm and 10 cm.
Reference trajectory: every --every-th scan, deskewed by the estimate, registered alone to the reference cloud by
  point-to-plane ICP from the aligned estimate (inliers within 0.3 -> 0.05 m); kept when its median residual is under
  2 cm and 60 % of its points are inliers. ATE: RMSE of the position after an SE(3) fit of the estimate to it;
  rpe_2m: translation error over 2 m of reference path, mean, in % (as the KITTI measure on short segments).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p13_mine_stream import LIDAR, ros1_store, scan_points  # noqa: E402

MIN_RANGE = 0.4


def voxel_mean(p, v):
    k = np.floor(p / v).astype(np.int64)
    _, inv, cnt = np.unique(k, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    out = np.zeros((len(cnt), 3))
    np.add.at(out, inv, p)
    return out / cnt[:, None], cnt


def normals(p, k=12, batch=500_000):
    tree = cKDTree(p)
    n = np.zeros((len(p), 3), np.float32)
    planar = np.zeros(len(p), bool)
    for s in range(0, len(p), batch):
        _, idx = tree.query(p[s:s + batch], k=k, workers=-1)
        q = p[idx] - p[idx].mean(1, keepdims=True)
        w, v = np.linalg.eigh(np.einsum('nki,nkj->nij', q, q))
        n[s:s + batch] = v[:, :, 0]
        planar[s:s + batch] = w[:, 0] < 0.15 * w[:, 1]
    return n, planar


def build_cache(las, out):
    import laspy
    chunks = []
    with laspy.open(las) as f:
        for c in f.chunk_iterator(10_000_000):
            p = np.stack([c.x, c.y, c.z], 1)
            chunks.append(voxel_mean(p, 0.03)[0])
            print(len(chunks), file=sys.stderr, flush=True)
    p, _ = voxel_mean(np.concatenate(chunks), 0.03)
    n, planar = normals(p)
    np.savez_compressed(out, p=p.astype(np.float64), n=n.astype(np.float32), planar=planar)
    print('reference voxels', len(p))


def se3(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def icp(src, ref, tree, nrm, planar, T, dists, iters=30):
    """point-to-plane (point-to-point where the normal is not defined) Gauss-Newton; returns T, residuals."""
    for it in range(iters):
        d_max = dists[min(it * len(dists) // iters, len(dists) - 1)]
        s = src @ T[:3, :3].T + T[:3, 3]
        dd, j = tree.query(s, distance_upper_bound=d_max, workers=-1)
        ok = np.isfinite(dd)
        if ok.sum() < 50:
            break
        s_, r_, n_ = s[ok], ref[j[ok]], nrm[j[ok]].astype(np.float64)
        pl = planar[j[ok]]
        # plane rows
        e = np.einsum('ij,ij->i', s_ - r_, n_)
        J = np.hstack([np.cross(s_, n_), n_])
        A, b = J[pl], e[pl]
        # point rows for non-planar
        if (~pl).any():
            q = s_[~pl]
            for ax in range(3):
                ea = np.zeros(3)
                ea[ax] = 1
                A = np.vstack([A, np.hstack([np.cross(q, ea), np.tile(ea, (len(q), 1))])])
                b = np.concatenate([b, (q - r_[~pl])[:, ax]])
        x = np.linalg.lstsq(A.T @ A + 1e-9 * np.eye(6), -A.T @ b, rcond=None)[0]
        dT = se3(Rotation.from_rotvec(x[:3]).as_matrix(), x[3:])
        T = dT @ T
        if np.linalg.norm(x) < 1e-6:
            break
    s = src @ T[:3, :3].T + T[:3, 3]
    dd, j = tree.query(s, workers=-1)
    res = np.where(planar[j], np.abs(np.einsum('ij,ij->i', s - ref[j], nrm[j])), dd)
    return T, res, dd


def occupancy(p, res, lo, shape):
    img = np.zeros(shape, np.float32)
    ij = np.floor((p[:, :2] - lo) / res).astype(int)
    ok = (ij >= 0).all(1) & (ij[:, 0] < shape[0]) & (ij[:, 1] < shape[1])
    img[ij[ok, 0], ij[ok, 1]] = 1
    return img


def floor_level(p):
    return np.percentile(p[:, 2], 2)


def coarse(mp, ref):
    """yaw grid + FFT xy + floor height: T taking map points into the reference frame."""
    res = 0.1
    fr, fm = floor_level(ref), floor_level(mp)
    wr = ref[(ref[:, 2] > fr + 0.3) & (ref[:, 2] < fr + 2.5)]
    wm = mp[(mp[:, 2] > fm + 0.3) & (mp[:, 2] < fm + 2.5)]
    lo = wr[:, :2].min(0) - 30
    shape = tuple(int(x) for x in np.ceil((wr[:, :2].max(0) + 30 - lo) / res))
    R_img = np.fft.rfft2(occupancy(wr, res, lo, shape))
    cm = wm[:, :2].mean(0)
    best = (-1, None)
    for yaw in np.radians(np.arange(0, 360, 2)):
        Rz = Rotation.from_euler('z', yaw).as_matrix()
        q = (wm - [*cm, 0]) @ Rz.T
        q[:, :2] += lo + np.array(shape) * res / 2  # centre the map in the image frame
        M_img = np.fft.rfft2(occupancy(q, res, lo, shape))
        cc = np.fft.irfft2(R_img * np.conj(M_img), s=shape)
        k = np.unravel_index(np.argmax(cc), shape)
        if cc[k] > best[0]:
            sh = np.array(k, float)
            sh[sh > np.array(shape) / 2] -= np.array(shape)[sh > np.array(shape) / 2]
            best = (cc[k], yaw, sh * res)
    _, yaw, sh = best
    Rz = Rotation.from_euler('z', yaw).as_matrix()
    t = -Rz @ np.array([*cm, 0]) + np.array([*(lo + np.array(shape) * res / 2 + sh), 0])
    t[2] = fr - fm
    return se3(Rz, t), float(np.degrees(yaw)), float(best[0]) / max(len(np.unique(np.floor(wm[:, :2] / res), axis=0)), 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='?')
    ap.add_argument('est', nargs='?')
    ap.add_argument('ref', nargs='?')
    ap.add_argument('--cache', nargs=2)
    ap.add_argument('--json')
    ap.add_argument('--map')
    ap.add_argument('--every', type=int, default=5)
    ap.add_argument('--stamp', choices=('end', 'start'), default='end')
    a = ap.parse_args()
    if a.cache:
        build_cache(*a.cache)
        return
    from rosbags.rosbag1 import Reader
    z = np.load(a.ref)
    ref, nrm, planar = z['p'], z['n'], z['planar']
    tree = cKDTree(ref)
    e = np.loadtxt(a.est, ndmin=2)
    te = e[:, 0]
    sl = Slerp(te, Rotation.from_quat(e[:, 4:8]))

    def pose_at(t):
        t = np.clip(t, te[0], te[-1])
        return sl(t).as_matrix(), np.stack([np.interp(t, te, e[:, i]) for i in (1, 2, 3)], -1)

    scans = []
    with Reader(a.bag) as r:
        st = ros1_store(r)
        for c, _, raw in r.messages(connections=[c for c in r.connections if c.topic == LIDAR]):
            us, o = scan_points(st.deserialize_ros1(raw, c.msgtype), a.stamp)
            p = np.stack([o['x'], o['y'], o['z']], 1).astype(np.float64)
            keep = np.linalg.norm(p, axis=1) >= MIN_RANGE
            scans.append((us * 1e-6, p[keep], o['t'][keep].astype(np.float64)))
    world, per_scan = [], []
    for k, (t0, p, tt) in enumerate(scans):
        R, t = pose_at(t0 + tt)
        w = np.einsum('nij,nj->ni', R, p) + t
        world.append(voxel_mean(w, 0.05)[0])
        per_scan.append(w)
    mp, _ = voxel_mean(np.concatenate(world), 0.05)
    T0, yaw, score = coarse(mp, ref)
    T, res, dd = icp(mp, ref, tree, nrm, planar, T0, [1.0, 0.5, 0.3, 0.2, 0.1], iters=40)
    rt = np.minimum(res, 0.5)
    out = {'est': a.est, 'scans': len(scans), 'map_voxels': len(mp), 'coarse_yaw_deg': yaw, 'coarse_score': score,
           'map_mean_m': float(rt.mean()), 'map_median_m': float(np.median(res)), 'map_p95_m': float(np.percentile(res, 95)),
           'map_within_5cm': float((res < 0.05).mean()), 'map_within_10cm': float((res < 0.10).mean())}
    # reference trajectory
    refT, estT, refTime, kept = [], [], [], 0
    for k in range(0, len(scans), a.every):
        t0, p, tt = scans[k]
        if len(p) < 500:
            continue
        R0, t0p = pose_at(np.array([t0]))
        Te = se3(R0[0], t0p[0])
        # deskew into the scan-start frame with the estimate, then register alone
        local = (per_scan[k] - Te[:3, 3]) @ Te[:3, :3]
        sub = voxel_mean(local, 0.1)[0]
        Ts, r_, d_ = icp(sub, ref, tree, nrm, planar, T @ Te, [0.3, 0.2, 0.1, 0.05], iters=20)
        if np.median(r_) < 0.02 and (d_ < 0.1).mean() > 0.6:
            refT.append(Ts)
            estT.append(Te)
            refTime.append(t0)
            kept += 1
    out['ref_scans_tried'] = len(range(0, len(scans), a.every))
    out['ref_scans_kept'] = kept
    if kept >= 3:
        P = np.array([x[:3, 3] for x in refT])
        Q = np.array([x[:3, 3] for x in estT])
        mu_p, mu_q = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((Q - mu_q).T @ (P - mu_p))
        D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
        Ra = Vt.T @ D @ U.T
        Qa = (Q - mu_q) @ Ra.T + mu_p
        out['ate_m'] = float(np.sqrt(((Qa - P) ** 2).sum(1).mean()))
        out['ate_max_m'] = float(np.sqrt(((Qa - P) ** 2).sum(1)).max())
        dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
        out['ref_path_m'] = float(dist[-1])
        errs = []
        for i in range(len(P)):
            j = np.searchsorted(dist, dist[i] + 2.0)
            if j >= len(P):
                break
            dE = np.linalg.inv(estT[i]) @ estT[j]
            dR = np.linalg.inv(refT[i]) @ refT[j]
            errs.append(np.linalg.norm((np.linalg.inv(dE) @ dR)[:3, 3]) / (dist[j] - dist[i]) * 100)
        out['rpe_2m_pct'] = float(np.mean(errs)) if errs else None
        if a.json:
            np.savetxt(Path(a.json).with_suffix('.reftraj.txt'),
                       np.array([[tk, *x[:3, 3]] for tk, x in zip(refTime, refT)]))
    if a.map:
        np.savez_compressed(a.map, p=(mp @ T[:3, :3].T + T[:3, 3]).astype(np.float32), res=res.astype(np.float32),
                            T=T)
    text = json.dumps(out, indent=1)
    print(text)
    if a.json:
        open(a.json, 'w').write(text + '\n')


if __name__ == '__main__':
    main()
