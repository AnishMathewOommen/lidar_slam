"""pairs.py DIR POSES KIND: GICP between consecutive scans (k -> k+1), truth from POSES (velo, TUM) or real10 (KIND=real).
Prints the mean/sum of pitch and z errors of the estimated relative motion."""
import sys
import numpy as np, small_gicp
from scipy.spatial.transform import Rotation as R, Slerp
d, poses, kind = sys.argv[1], sys.argv[2], sys.argv[3]; sel = sys.argv[4] if len(sys.argv) > 4 else "all"
def tum(p): a = np.loadtxt(p); return a[np.argsort(a[:, 0])]
def T(a, t):
    m = np.eye(4); m[:3, :3] = Slerp(a[:, 0], R.from_quat(a[:, 4:8]))([t]).as_matrix()[0]
    m[:3, 3] = [np.interp(t, a[:, 0], a[:, k]) for k in (1, 2, 3)]; return m
P = tum(poses); tt = P[:, 0]
if kind == 'real':
    ref = tum('/home/user/bench/depth182/p20/run_real10/trajectory_optimized.tum')
    E = np.eye(4); E[:3, :3] = R.from_quat([-0.007412088, 0.001015086, 0.000385188, 0.999971941]).as_matrix(); E[:3, 3] = [0.810543972, -0.307054372, 0.802723995]
    V = [T(ref, t) @ E for t in tt]
else:
    V = [T(P, t) for t in tt]
def load(k):
    a = np.fromfile(f'{d}/{k:06d}.bin', '<f4').reshape(-1, 4)[:, :3].astype(np.float64); r = np.linalg.norm(a, axis=1)
    k = (r > 2) & (r < 80)
    if sel == "above": k &= a[:, 2] > -1.4
    if sel == "ground": k &= a[:, 2] <= -1.4
    return a[k]
pe, ze, ye = [], [], []
prev = load(0)
for k in range(len(tt) - 1):
    cur = load(k + 1)
    if tt[k + 1] - tt[k] > 0.25: prev = cur; continue
    gt = np.linalg.inv(V[k]) @ V[k + 1]
    res = small_gicp.align(prev, cur, init_T_target_source=gt, registration_type='GICP', downsampling_resolution=0.3, max_correspondence_distance=1.0, num_threads=8)
    err = np.linalg.inv(gt) @ res.T_target_source
    eul = R.from_matrix(err[:3, :3]).as_euler('zyx', degrees=True)
    pe.append(eul[1]); ye.append(eul[0]); ze.append((gt[:3, :3] @ err[:3, 3])[2]); prev = cur
pe, ze, ye = map(np.array, (pe, ze, ye))
print(f'{d:10s} pairs {len(pe)}: pitch err mean {pe.mean():+.4f} deg (sum {pe.sum():+.2f}, sd {pe.std():.3f}) | z err mean {100*ze.mean():+.2f} cm | yaw mean {ye.mean():+.4f}')
