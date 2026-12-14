"""TUM trajectory of the IMU (OXTS body) frame -> image_02 poses for the segment frames.
usage: tum_to_poses.py TRAJ.tum ARM [--time-offset S]"""
import sys

import numpy as np

from common import FRAMES, WORK, cam2_calib, interp_poses, read_tum

traj, arm = sys.argv[1], sys.argv[2]
off = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
T_imu_cam, _, _, _, _ = cam2_calib()
stamps = np.loadtxt(WORK / 'euroc0018/frames.csv', delimiter=',', skiprows=1)
t_of = {int(f): ts * 1e-9 for f, ts in stamps}
t, xyz, q = read_tum(traj)
T = interp_poses(t + off, xyz, q, np.array([t_of[f] for f in FRAMES]))
rows = [[f] + list((Ti @ T_imu_cam)[:3].ravel()) for f, Ti in zip(FRAMES, T) if np.isfinite(Ti).all()]
(WORK / f'exp/{arm}').mkdir(parents=True, exist_ok=True)
np.savetxt(WORK / f'exp/{arm}/poses.txt', np.array(rows), header='frame T_w_c(3x4 row-major)')
print(arm, len(rows), 'poses')
