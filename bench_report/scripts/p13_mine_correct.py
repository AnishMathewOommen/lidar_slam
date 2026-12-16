#!/usr/bin/env python3
"""Dense trajectory from a backend run (bench_report/data/mine_2026-12-02/plan.txt): every odometry pose corrected by
the backend's correction C = T_opt * inv(T_raw) at its nodes, C interpolated in time between nodes (slerp + linear),
held constant before the first and after the last node.

  p13_mine_correct.py ODOM_tum.txt RAW_tum.txt OPT_tum.txt OUT_tum.txt
"""
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def mats(e):
    T = np.tile(np.eye(4), (len(e), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(e[:, 4:8]).as_matrix()
    T[:, :3, 3] = e[:, 1:4]
    return T


def main():
    od, raw, opt = (np.loadtxt(p, ndmin=2) for p in sys.argv[1:4])
    common, ir, io = np.intersect1d(np.round(raw[:, 0], 6), np.round(opt[:, 0], 6), return_indices=True)
    raw, opt = raw[ir], opt[io]
    C = mats(opt) @ np.linalg.inv(mats(raw))
    tn = raw[:, 0]
    t = np.clip(od[:, 0], tn[0], tn[-1])
    Rc = Slerp(tn, Rotation.from_matrix(C[:, :3, :3]))(t).as_matrix()
    tc = np.stack([np.interp(t, tn, C[:, i, 3]) for i in range(3)], 1)
    To = mats(od)
    out = np.einsum('nij,njk->nik', Rc, To[:, :3, :3])
    pos = np.einsum('nij,nj->ni', Rc, To[:, :3, 3]) + tc
    q = Rotation.from_matrix(out).as_quat()
    np.savetxt(sys.argv[4], np.column_stack([od[:, 0], pos, q]), fmt='%.9f')
    print(f'nodes {len(tn)}, odometry poses {len(od)}, max correction {np.linalg.norm(C[:, :3, 3], axis=1).max():.3f} m')


if __name__ == '__main__':
    main()
