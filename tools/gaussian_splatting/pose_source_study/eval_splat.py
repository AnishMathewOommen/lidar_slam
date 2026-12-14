"""Score a trained splat on the 25 held-out views, rendered two ways:
  self : at the arm's own (estimated) poses           -> the usual 3DGS PSNR
  true : at the true poses mapped by one Sim(3)        -> what a simulator / robot sees
Colour: PSNR / SSIM-free L1 vs the photo. Depth: rendered depth (x Sim(3) scale = metres) vs the
LiDAR scan of that frame projected into the camera: AbsRel median, % within 5 %.
usage: eval_splat.py DATASET_DIR"""
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from common import WORK, cam2_calib

D = Path(sys.argv[1])
B = os.environ.get('VISLOC_EXAMPLES', '/home/user/rsasaki0109/visloc-rs/target/release/examples') + '/gsplat_render_server'
_, T_velo_cam, K, w, h = cam2_calib()
T_cam_velo = np.linalg.inv(T_velo_cam)
s = float((D / 'sim3.txt').read_text().split()[0])
scans = np.load(WORK / 'exp/scans.npz')


def read_images(path):
    lines = [l for l in Path(path).read_text().splitlines() if not l.startswith('#')]
    out = {}
    for l in lines[::2]:
        v = l.split()
        q = [float(x) for x in v[1:5]]
        R = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        out[v[9]] = (R, np.array([float(x) for x in v[5:8]]))
    return out


true_poses = read_images(D / 'eval_gt/sparse/0/images.txt')
own = read_images(D / 'sparse/0/images.txt')
names = sorted(true_poses)
cam = f'PINHOLE {w} {h} {K[0,0]} {K[1,1]} {K[0,2]} {K[1,2]}'
p = subprocess.Popen([B, '--ply', str(D / 'scene.ply'), '--camera', cam, '--depth'],
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)


def render(R, t):
    p.stdin.write((' '.join(f'{x:.9f}' for x in list(R.ravel()) + list(t)) + '\n').encode())
    p.stdin.flush()
    rgb = np.frombuffer(p.stdout.read(w * h * 3), np.uint8).reshape(h, w, 3)
    dep = np.frombuffer(p.stdout.read(w * h * 4), '<f4').reshape(h, w)
    return rgb, dep


def lidar_depth(frame):
    v = scans[str(frame)]
    pc = (T_cam_velo[:3, :3] @ v.T).T + T_cam_velo[:3, 3]
    pc = pc[(pc[:, 2] > 1.0) & (pc[:, 2] < 60)]
    uv = (K @ pc.T).T
    u, v_ = (uv[:, 0] / uv[:, 2]).astype(int), (uv[:, 1] / uv[:, 2]).astype(int)
    ok = (u >= 0) & (u < w) & (v_ >= 0) & (v_ < h)
    d = np.full((h, w), np.inf)
    np.minimum.at(d, (v_[ok], u[ok]), pc[ok, 2])
    d[np.isinf(d)] = 0
    return d


res = {}
for mode, poses in (('self', own), ('true', true_poses)):
    psnrs, absrel, within = [], [], []
    for n in names:
        R, t = poses[n]
        rgb, dep = render(R, t)
        gt = np.asarray(Image.open(D / 'images' / n).convert('RGB')).astype(float)
        mse = ((rgb.astype(float) - gt) ** 2).mean() / 255 ** 2
        psnrs.append(-10 * np.log10(mse))
        L = lidar_depth(int(n.split('.')[0]))
        m = (L > 0) & (dep > 0)
        rel = np.abs(dep[m] * s - L[m]) / L[m]
        absrel.append(np.median(rel))
        within.append((rel < 0.05).mean())
        if mode == 'true' and n == names[len(names) // 2]:
            Image.fromarray(rgb).save(D / f'render_true_{n}')
        if mode == 'self' and n == names[len(names) // 2]:
            Image.fromarray(rgb).save(D / f'render_self_{n}')
    res[mode] = dict(psnr=float(np.mean(psnrs)), psnr_min=float(np.min(psnrs)),
                     depth_absrel_median=float(np.median(absrel)), depth_within5=float(np.mean(within)),
                     psnr_per_view=[round(x, 2) for x in psnrs])
p.stdin.close()
p.wait()
res['dataset'] = D.name
res['sim3_scale'] = s
(D / 'eval.json').write_text(json.dumps(res, indent=1))
print(D.name, {m: {k: round(v, 3) for k, v in res[m].items() if k != 'psnr_per_view'} for m in ('self', 'true')})
