"""snap.py SIM GONLY POSES GRD SNAP OUT: emulate GROUND_SNAP_M = SNAP: a splat return less than SNAP above the ground
field takes the ground-only render's range for the same beam (dropped if that beam has none)."""
import sys, os, struct, numpy as np
from scipy.spatial.transform import Rotation as R
sim, gon, poses, grd, snap, out = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]), sys.argv[6]
os.makedirs(out, exist_ok=True)
b = open(grd, 'rb').read(); nx, ny = struct.unpack_from('<II', b, 8); x0, y0, c = struct.unpack_from('<ddd', b, 16)
H = np.frombuffer(b, '<f4', nx * ny, 40).reshape(ny, nx)
P = np.loadtxt(poses); P = P[np.argsort(P[:, 0])]
def beams(a):
    r = np.linalg.norm(a[:, :3], axis=1); el = np.degrees(np.arcsin(a[:, 2] / r)); az = np.degrees(np.arctan2(a[:, 1], a[:, 0])) % 360
    return (np.rint(az / 0.2).astype(int) % 1800) * 64 + np.rint((el - 2.0) / (-26.8 / 63)).astype(int), r
n = 0
for k in range(len(P)):
    a = np.fromfile(f'{sim}/{k:06d}.bin', '<f4').reshape(-1, 4); g = np.fromfile(f'{gon}/{k:06d}.bin', '<f4').reshape(-1, 4)
    ka, ra = beams(a); kg, rg = beams(g); G = np.full(1800 * 64, np.nan); G[kg] = rg
    w = a[:, :3].astype(np.float64) @ R.from_quat(P[k, 4:8]).as_matrix().T + P[k, 1:4]
    ix = np.clip(np.floor((w[:, 0] - x0) / c).astype(int), 0, nx - 1); iy = np.clip(np.floor((w[:, 1] - y0) / c).astype(int), 0, ny - 1)
    h = w[:, 2] - H[iy, ix]; splat = np.abs(ra - G[ka]) >= 1e-3
    sw = splat & (h < snap); gr = G[ka[sw]]; ok = np.isfinite(gr)
    a2 = a.copy(); idx = np.where(sw)[0]; a2[idx[ok], :3] *= (gr[ok] / ra[idx[ok]])[:, None]
    drop = np.zeros(len(a), bool); drop[idx[~ok]] = True; n += sw.sum()
    a2[~drop].tofile(f'{out}/{k:06d}.bin')
print('switched per scan', n / len(P))
