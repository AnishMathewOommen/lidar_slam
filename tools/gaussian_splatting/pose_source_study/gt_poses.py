"""OXTS ground truth (GPS/INS) for image_02 of every segment frame -> exp/gt/poses.txt."""
import numpy as np

from common import FRAMES, WORK, cam2_calib, read_tum

T_imu_cam, _, _, _, _ = cam2_calib()
t, xyz, q = read_tum(WORK / 'euroc0018/gt_imu.tum')   # one row per sync frame
from scipy.spatial.transform import Rotation
rows = []
for f in FRAMES:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(q[f]).as_matrix()
    T[:3, 3] = xyz[f]
    rows.append([f] + list((T @ T_imu_cam)[:3].ravel()))
(WORK / 'exp/gt').mkdir(parents=True, exist_ok=True)
np.savetxt(WORK / 'exp/gt/poses.txt', np.array(rows), header='frame T_w_c(3x4 row-major)')
print('gt', len(rows), 'path length', np.linalg.norm(np.diff(np.array(rows)[:, [4, 8, 12]], axis=0), axis=1).sum())
