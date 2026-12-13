"""nogsub.py SIM GONLY OUT SUB: drop the splat returns of beams with no ground-field hit that match SUB
(up: sensor z > 0; down: z <= 0; far: range > 40 m; near: range <= 40 m; upbeam: beam elevation >= 0)."""
import sys, os, numpy as np
sim, gon, out, sub = sys.argv[1:5]; os.makedirs(out, exist_ok=True)
def beams(a):
    r = np.linalg.norm(a[:, :3], axis=1); el = np.degrees(np.arcsin(a[:, 2] / r)); az = np.degrees(np.arctan2(a[:, 1], a[:, 0])) % 360
    return (np.rint(az / 0.2).astype(int) % 1800) * 64 + np.rint((el - 2.0) / (-26.8 / 63)).astype(int), r, el
k = 0; tot = 0
while os.path.exists(f'{sim}/{k:06d}.bin'):
    a = np.fromfile(f'{sim}/{k:06d}.bin', '<f4').reshape(-1, 4); g = np.fromfile(f'{gon}/{k:06d}.bin', '<f4').reshape(-1, 4)
    ka, ra, el = beams(a); kg, rg, _ = beams(g); G = np.full(1800 * 64, np.nan); G[kg] = rg
    m = np.isnan(G[ka]) & {'up': a[:, 2] > 0, 'down': a[:, 2] <= 0, 'far': ra > 40, 'near': ra <= 40, 'upbeam': el >= -0.01}[sub]
    a[~m].tofile(f'{out}/{k:06d}.bin'); tot += m.sum(); k += 1
print(sub, 'dropped per scan', round(tot / k))
