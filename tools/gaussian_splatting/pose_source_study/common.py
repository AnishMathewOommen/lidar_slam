"""Shared helpers for the KITTI 0018 pose-source experiment."""
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

WORK = Path(os.environ.get('STUDY_WORK', '/home/user/work'))
RAW = WORK / 'kitti_raw/2011_09_30'
SYNC = RAW / '2011_09_30_drive_0018_sync'
FRAMES = list(range(2, 399, 2))          # segment a: 199 images, as the earlier comparison
SCALE = 0.5                              # image downscale for 3DGS


def read_calib(path):
    out = {}
    for line in Path(path).read_text().splitlines():
        k, _, v = line.partition(':')
        try:
            out[k.strip()] = np.array(v.split(), dtype=float)
        except ValueError:
            pass
    return out


def rigid(R, t):
    m = np.eye(4)
    m[:3, :3] = np.reshape(R, (3, 3))
    m[:3, 3] = t
    return m


def cam2_calib():
    """Return (T_imu_cam2, K at SCALE, width, height) for the rectified left colour camera."""
    c2c = read_calib(RAW / 'calib_cam_to_cam.txt')
    v2c = read_calib(RAW / 'calib_velo_to_cam.txt')
    i2v = read_calib(RAW / 'calib_imu_to_velo.txt')
    T_cam0_velo = rigid(v2c['R'], v2c['T'])
    T_velo_imu = rigid(i2v['R'], i2v['T'])
    R_rect = np.eye(4)
    R_rect[:3, :3] = c2c['R_rect_00'].reshape(3, 3)
    P = c2c['P_rect_02'].reshape(3, 4)
    fx, fy = P[0, 0], P[1, 1]
    shift = np.eye(4)
    shift[:3, 3] = [P[0, 3] / fx, P[1, 3] / fy, P[2, 3]]
    T_cam2_imu = shift @ R_rect @ T_cam0_velo @ T_velo_imu
    T_cam2_velo = shift @ R_rect @ T_cam0_velo
    w, h = c2c['S_rect_02']
    K = np.array([[fx * SCALE, 0, P[0, 2] * SCALE], [0, fy * SCALE, P[1, 2] * SCALE], [0, 0, 1]])
    return np.linalg.inv(T_cam2_imu), np.linalg.inv(T_cam2_velo), K, int(w * SCALE), int(h * SCALE)


def frame_stamps():
    """Sync frame index -> image_02 timestamp (seconds, as kitti_raw_to_euroc reads them)."""
    import datetime as dt
    out = []
    for line in (SYNC / 'oxts/timestamps.txt').read_text().splitlines():
        day, clock = line.strip().split(' ')
        whole, frac = clock.split('.')
        s = dt.datetime.strptime(f'{day} {whole}', '%Y-%m-%d %H:%M:%S').replace(tzinfo=dt.timezone.utc)
        out.append(s.timestamp() + float('0.' + frac))
    return np.array(out)


def read_tum(path):
    a = np.loadtxt(path, comments='#')
    return a[:, 0], a[:, 1:4], a[:, 4:8]     # t, xyz, qxyzw


def interp_poses(t, xyz, q, query):
    """World-from-body 4x4 at query times (linear / slerp); NaN outside the range."""
    order = np.argsort(t)
    t, xyz, q = t[order], xyz[order], q[order]
    out = np.full((len(query), 4, 4), np.nan)
    ok = (query >= t[0]) & (query <= t[-1])
    slerp = Slerp(t, Rotation.from_quat(q))
    R = slerp(query[ok]).as_matrix()
    p = np.stack([np.interp(query[ok], t, xyz[:, i]) for i in range(3)], 1)
    out[ok] = np.eye(4)
    out[ok, :3, :3] = R
    out[ok, :3, 3] = p
    return out


def umeyama(src, dst, with_scale=True):
    """s, R, t minimising |dst - (s R src + t)|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    cov = xd.T @ xs / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    s = np.trace(np.diag(D) @ S) / xs.var(0).sum() if with_scale else 1.0
    t = mu_d - s * R @ mu_s
    return s, R, t


def write_colmap(out, names, T_w_c, K, w, h, points=None, colors=None):
    """COLMAP text model (PINHOLE) for gsplat_train; T_w_c are world-from-camera (OpenCV)."""
    sp = Path(out) / 'sparse/0'
    sp.mkdir(parents=True, exist_ok=True)
    (sp / 'cameras.txt').write_text(f'1 PINHOLE {w} {h} {K[0,0]} {K[1,1]} {K[0,2]} {K[1,2]}\n')
    lines = []
    for i, (n, T) in enumerate(zip(names, T_w_c), 1):
        Tcw = np.linalg.inv(T)
        qx, qy, qz, qw = Rotation.from_matrix(Tcw[:3, :3]).as_quat()
        tx, ty, tz = Tcw[:3, 3]
        lines.append(f'{i} {qw} {qx} {qy} {qz} {tx} {ty} {tz} 1 {n}\n\n')
    (sp / 'images.txt').write_text(''.join(lines))
    with open(sp / 'points3D.txt', 'w') as f:
        if points is not None:
            for i, (p, c) in enumerate(zip(points, colors), 1):
                f.write(f'{i} {p[0]} {p[1]} {p[2]} {int(c[0])} {int(c[1])} {int(c[2])} 0\n')
