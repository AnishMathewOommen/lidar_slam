"""split.py SIM GONLY OUT_GROUND OUT_SPLAT: split simulated scans per beam into ground-field hits (range equal to the
ground-only render of the same pose) and splat returns."""
import sys, os, numpy as np
sim, gon, og, osp = sys.argv[1:5]; os.makedirs(og, exist_ok=True); os.makedirs(osp, exist_ok=True)
def beams(a):
    r = np.linalg.norm(a[:, :3], axis=1); el = np.degrees(np.arcsin(a[:, 2] / r)); az = np.degrees(np.arctan2(a[:, 1], a[:, 0])) % 360
    return (np.rint(az / 0.2).astype(int) % 1800) * 64 + np.rint((el - 2.0) / (-26.8 / 63)).astype(int), r
fr = []; k = 0
while os.path.exists(f'{sim}/{k:06d}.bin'):
    a = np.fromfile(f'{sim}/{k:06d}.bin', '<f4').reshape(-1, 4); b = np.fromfile(f'{gon}/{k:06d}.bin', '<f4').reshape(-1, 4)
    ka, ra = beams(a); kb, rb = beams(b); G = np.full(1800 * 64, np.nan); G[kb] = rb
    g = np.abs(ra - G[ka]) < 1e-3
    a[g].tofile(f'{og}/{k:06d}.bin'); a[~g].tofile(f'{osp}/{k:06d}.bin'); fr.append(g.mean()); k += 1
print(k, 'scans; ground-field fraction', round(float(np.mean(fr)), 3))
