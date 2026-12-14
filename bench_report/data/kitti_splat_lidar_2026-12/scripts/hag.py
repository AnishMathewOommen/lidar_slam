"""hag.py SPLATDIR POSES GRD [CUT OUT_GF OUT]: splat returns' height above the ground field by range; with CUT, write
scans = ground-field hits (OUT_GF) + splat returns at least CUT m above the ground to OUT."""
import sys, os, struct, numpy as np
from scipy.spatial.transform import Rotation as R
sp, poses, grd = sys.argv[1:4]; cut = float(sys.argv[4]) if len(sys.argv) > 4 else None
b = open(grd, 'rb').read(); nx, ny = struct.unpack_from('<II', b, 8); x0, y0, c = struct.unpack_from('<ddd', b, 16)
H = np.frombuffer(b, '<f4', nx * ny, 40).reshape(ny, nx)
P = np.loadtxt(poses); P = P[np.argsort(P[:, 0])]; rows = []
if cut is not None: os.makedirs(sys.argv[6], exist_ok=True)
for k in range(len(P)):
    a = np.fromfile(f'{sp}/{k:06d}.bin', '<f4').reshape(-1, 4)
    w = a[:, :3].astype(np.float64) @ R.from_quat(P[k, 4:8]).as_matrix().T + P[k, 1:4]
    ix = np.clip(np.floor((w[:, 0] - x0) / c).astype(int), 0, nx - 1); iy = np.clip(np.floor((w[:, 1] - y0) / c).astype(int), 0, ny - 1)
    h = w[:, 2] - H[iy, ix]; r = np.linalg.norm(a[:, :3], axis=1)
    if cut is None: rows.append(np.c_[r, h, a[:, 0]])
    else:
        keep = ~(h < cut)
        np.concatenate([np.fromfile(f'{sys.argv[5]}/{k:06d}.bin', '<f4').reshape(-1, 4), a[keep]]).tofile(f'{sys.argv[6]}/{k:06d}.bin')
if cut is None:
    A = np.concatenate(rows)
    for lo, hi in [(2, 10), (10, 20), (20, 40), (40, 80)]:
        for side, m in (('front', A[:, 2] > 0), ('back', A[:, 2] <= 0)):
            s = A[(A[:, 0] >= lo) & (A[:, 0] < hi) & m, 1]
            print(f'{lo:2d}-{hi:2d} m {side:5s}: n {len(s):7d}, share h<0.3 {np.mean(s<0.3):.3f}, 0.3-1 m {np.mean((s>=0.3)&(s<1)):.3f}, nan {np.isnan(s).mean():.3f}')
