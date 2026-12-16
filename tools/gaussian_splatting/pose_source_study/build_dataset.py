"""COLMAP dataset for gsplat_train from an arm's poses.
usage: build_dataset.py ARM INIT   (INIT: lidar = scans placed with ARM's poses, sfm = SfM points,
                                    lidar_s = scans placed with ARM's poses times the GT Sim(3) scale)
Also writes the held-out evaluation set at the GT poses mapped into ARM's frame (one Sim(3) fitted
on the training-view camera centres): ARM_INIT/eval_gt/."""
import shutil
import sys

import numpy as np
from PIL import Image

from common import FRAMES, WORK, cam2_calib, umeyama, write_colmap
from eval_poses import load

arm, init = sys.argv[1], sys.argv[2]
T_imu_cam, T_velo_cam, K, w, h = cam2_calib()
T_cam_velo = np.linalg.inv(T_velo_cam)
poses = load(arm)
gt = load('gt')
frames = [f for f in FRAMES if f in poses]
names = [f'{f:06d}.png' for f in frames]
held = {n for i, n in enumerate(sorted(names)) if i % 8 == 0}           # gsplat_train's split
train = [f for f, n in zip(frames, names) if n not in held]

# one Sim(3) arm -> GT on the training views only
P = np.array([poses[f][:3, 3] for f in train])
G = np.array([gt[f][:3, 3] for f in train])
s, R, t = umeyama(P, G, True)
scale_fix = s if init == 'lidar_s' else 1.0
if scale_fix != 1.0:
    for f in frames:
        poses[f][:3, 3] *= scale_fix
    s = s / scale_fix

out = WORK / f'exp/ds_{arm}_{init}'
shutil.rmtree(out, ignore_errors=True)
(out / 'images').mkdir(parents=True)
for n in names:
    shutil.copy(WORK / 'exp/images' / n, out / 'images' / n)

if init in ('lidar', 'lidar_s'):
    scans = np.load(WORK / 'exp/scans.npz')
    pts, cols = [], []
    rng = np.random.default_rng(0)
    for f, n in zip(frames, names):
        if n in held:
            continue
        v = scans[str(f)]
        pc = (T_cam_velo[:3, :3] @ v.T).T + T_cam_velo[:3, 3]
        z = pc[:, 2]
        ok = (z > 1.0) & (z < 40.0)
        uv = (K @ pc[ok].T).T
        uv = uv[:, :2] / uv[:, 2:]
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < w - 1) & (uv[:, 1] >= 0) & (uv[:, 1] < h - 1)
        img = np.asarray(Image.open(WORK / 'exp/images' / n))
        c = img[uv[inside, 1].astype(int), uv[inside, 0].astype(int)]
        pw = (poses[f][:3, :3] @ pc[ok][inside].T).T + poses[f][:3, 3]
        pts.append(pw)
        cols.append(c)
    pts, cols = np.concatenate(pts), np.concatenate(cols)
    keep = rng.choice(len(pts), min(400000, len(pts)), replace=False)
    pts, cols = pts[keep], cols[keep]
else:
    import pycolmap
    rec = pycolmap.Reconstruction(str(WORK / f'exp/{arm}/sparse'))
    pts = np.array([p.xyz for p in rec.points3D.values()])
    cols = np.array([p.color for p in rec.points3D.values()])

write_colmap(out, names, [poses[f] for f in frames], K, w, h, pts, cols)

# evaluation set: held-out views at the true poses, in this arm's frame
ev = out / 'eval_gt'
(ev / 'images').mkdir(parents=True)
ev_names, ev_T = [], []
for f, n in zip(frames, names):
    if n not in held:
        continue
    Tg = gt[f]
    T = np.eye(4)
    T[:3, :3] = R.T @ Tg[:3, :3]
    T[:3, 3] = R.T @ (Tg[:3, 3] - t) / s
    ev_names.append(n)
    ev_T.append(T)
    shutil.copy(WORK / 'exp/images' / n, ev / 'images' / n)
write_colmap(ev, ev_names, ev_T, K, w, h, np.zeros((1, 3)), np.zeros((1, 3)))
(out / 'sim3.txt').write_text(f'{s}\n{R.ravel().tolist()}\n{t.tolist()}\n')
print(arm, init, 'views', len(frames), 'held', len(held), 'points', len(pts), 'sim3 scale', s)
