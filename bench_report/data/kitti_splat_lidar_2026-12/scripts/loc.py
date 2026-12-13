"""loc.py MAPSCANS MAPPOSES QUERYDIR QUERYPOSES: GICP of the odd-index query scans against a map of the even-index map
scans; prints success rate and error percentiles (PLAN_phase32.md)."""
import sys, numpy as np, small_gicp
from scipy.spatial.transform import Rotation as R
ms, mp, qd, qp = sys.argv[1:5]
def tum(p): a = np.loadtxt(p); return a[np.argsort(a[:, 0])]
def T(row): m = np.eye(4); m[:3, :3] = R.from_quat(row[4:8]).as_matrix(); m[:3, 3] = row[1:4]; return m
def load(d, k):
    a = np.fromfile(f'{d}/{k:06d}.bin', '<f4').reshape(-1, 4)[:, :3].astype(np.float64); r = np.linalg.norm(a, axis=1)
    return a[(r > 2) & (r < 80)]
MP, QP = tum(mp), tum(qp)
pts = [(T(MP[k])[:3, :3] @ load(ms, k).T).T + MP[k, 1:4] for k in range(0, len(MP), 2)]
target, tree = small_gicp.preprocess_points(np.concatenate(pts), downsampling_resolution=0.2, num_threads=8)
P = np.eye(4); P[:3, :3] = R.from_euler('z', 1.0, degrees=True).as_matrix(); P[:3, 3] = [0.5, -0.3, 0.0]
te, ye, ev = [], [], []
for k in range(1, len(QP), 2):
    G = T(QP[k]); src, _ = small_gicp.preprocess_points(load(qd, k), downsampling_resolution=0.3, num_threads=8)
    res = small_gicp.align(target, src, tree, init_T_target_source=G @ P, registration_type='GICP',
                           max_correspondence_distance=1.0, num_threads=8)
    E = np.linalg.inv(G) @ res.T_target_source
    te.append(np.linalg.norm(E[:3, 3])); ev.append(E[:3, 3]); ye.append(abs(R.from_matrix(E[:3, :3]).as_euler('zyx', degrees=True)[0]))
te, ye = np.array(te), np.array(ye); ok = (te < 0.3) & (ye < 1.0)
print(f'{qd:22s} n {len(te)} success {100*ok.mean():5.1f} % | trans err median {te.median() if hasattr(te,"median") else np.median(te):.3f} p90 {np.percentile(te,90):.3f} max {te.max():.2f} m | yaw median {np.median(ye):.3f} deg')
ev = np.array(ev); ac = np.corrcoef(ev[:-1, 0], ev[1:, 0])[0, 1]; np.save(qd.rstrip('/').split('/')[-1] + '_err.npy', ev); print('lag-1 autocorrelation of the along-track error', round(ac, 2)); print('mean error in sensor frame (x fwd, y left, z up):', np.round(ev.mean(0), 3), 'sd', np.round(ev.std(0), 3))
