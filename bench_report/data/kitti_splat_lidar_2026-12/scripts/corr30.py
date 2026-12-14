"""corr30.py FIT|APPLY ...
FIT DUMP... TABLE.npy: median (sim - real)/real per (range, elevation) bin of above-road returns (real z > -1.4 m).
APPLY TABLE.npy SIM GONLY OUT: divide the range of each splat return (range differs from the ground-only render of the
same beam) by (1 + e) of its bin."""
import sys, os, numpy as np
rb = np.array([3, 6, 10, 15, 20, 30, 45, 60, 120]); eb = np.array([-25, -15, -10, -6, -3, -1, 0.5, 3])
def bins(r, el): return np.clip(np.digitize(r, rb) - 1, 0, len(rb) - 2), np.clip(np.digitize(el, eb) - 1, 0, len(eb) - 2)
if sys.argv[1] == 'FIT':
    E, Rr, El = [], [], []
    for p in sys.argv[2:-1]:
        for n, P, r, q, _ in np.load(p, allow_pickle=True):
            ok = (q > 0) & (P[:, 2] > -1.4); e = (q[ok] - r[ok]) / r[ok]; ok2 = np.abs(e) < 0.2
            E.append(e[ok2]); Rr.append(r[ok][ok2]); El.append(np.degrees(np.arcsin(P[ok][ok2, 2] / r[ok][ok2])))
    E, Rr, El = map(np.concatenate, (E, Rr, El)); i, j = bins(Rr, El); tab = np.zeros((len(rb) - 1, len(eb) - 1)); cnt = np.zeros_like(tab)
    for a in range(tab.shape[0]):
        for b in range(tab.shape[1]):
            k = (i == a) & (j == b); cnt[a, b] = k.sum(); tab[a, b] = np.median(E[k]) if k.sum() > 200 else 0.0
    np.save(sys.argv[-1], tab); print('range bins', rb, '\nelev bins', eb); print(np.round(100 * tab, 2)); print(cnt.astype(int))
else:
    tab = np.load(sys.argv[2]); sim, gon, out = sys.argv[3:6]; os.makedirs(out, exist_ok=True)
    def beams(a):
        r = np.linalg.norm(a[:, :3], axis=1); el = np.degrees(np.arcsin(a[:, 2] / r)); az = np.degrees(np.arctan2(a[:, 1], a[:, 0])) % 360
        return (np.rint(az / 0.2).astype(int) % 1800) * 64 + np.rint((el - 2.0) / (-26.8 / 63)).astype(int), r, el
    k = 0
    while os.path.exists(f'{sim}/{k:06d}.bin'):
        a = np.fromfile(f'{sim}/{k:06d}.bin', '<f4').reshape(-1, 4).astype(np.float64); g = np.fromfile(f'{gon}/{k:06d}.bin', '<f4').reshape(-1, 4)
        ka, ra, el = beams(a); kg, rg, _ = beams(g); G = np.full(1800 * 64, np.nan); G[kg] = rg
        sp = ~(np.abs(ra - G[ka]) < 1e-3); i, j = bins(ra, el)
        a[:, :3] *= np.where(sp, 1.0 / (1.0 + tab[i, j]), 1.0)[:, None]; a.astype('<f4').tofile(f'{out}/{k:06d}.bin'); k += 1
    print(k, 'scans corrected')
