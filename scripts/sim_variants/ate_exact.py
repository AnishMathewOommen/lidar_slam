#!/usr/bin/env python3
"""ATE of an estimated base trajectory against an exactly known LiDAR trajectory (a simulator's).

    python3 ate_exact.py TRUTH_LIDAR.tum EST_BASE.tum [qx qy qz qw x y z]

The last seven numbers are the LiDAR-to-base extrinsic (the odometry's extrinsic_lidar2base_quat_xyzw_xyz); the
truth's base pose is LiDAR pose * inv(extrinsic). Prints the SE(3)-aligned RMSE and maximum over the estimate's
stamps inside the truth's time span."""
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp


def load_tum(path):
    a = np.loadtxt(path, ndmin=2)
    return a[np.argsort(a[:, 0])]


def ate(truth, est, extrinsic=(0, 0, 0, 1, 0, 0, 0)):
    """(rmse, max, n) of `est` (base, TUM rows) against `truth` (LiDAR, TUM rows) after an SE(3) alignment."""
    e = np.eye(4)
    e[:3, :3] = R.from_quat(extrinsic[:4]).as_matrix()
    e[:3, 3] = extrinsic[4:7]
    t = est[:, 0][(est[:, 0] >= truth[0, 0]) & (est[:, 0] <= truth[-1, 0])]
    rot = Slerp(truth[:, 0], R.from_quat(truth[:, 4:8]))(t)
    q = np.stack([np.interp(t, truth[:, 0], truth[:, k]) for k in (1, 2, 3)], 1) + rot.apply(np.linalg.inv(e)[:3, 3])
    p = np.stack([np.interp(t, est[:, 0], est[:, k]) for k in (1, 2, 3)], 1)
    mp, mq = p.mean(0), q.mean(0)
    u, _, vt = np.linalg.svd((q - mq).T @ (p - mp))
    rm = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    err = np.linalg.norm(q - mq - (p - mp) @ rm.T, axis=1)
    return float(np.sqrt((err ** 2).mean())), float(err.max()), len(err)


if __name__ == '__main__':
    ext = [float(x) for x in sys.argv[3:10]] if len(sys.argv) >= 10 else [0, 0, 0, 1, 0, 0, 0]
    rmse, emax, n = ate(load_tum(sys.argv[1]), load_tum(sys.argv[2]), ext)
    print(f'{sys.argv[2]}: ATE RMSE {rmse:.3f} m, max {emax:.3f} m, n {n}')
