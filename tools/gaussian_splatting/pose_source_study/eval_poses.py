"""Compare each arm's image_02 poses with the OXTS ground truth on the segment frames."""
import json
import sys

import numpy as np

from common import FRAMES, WORK, umeyama


def load(arm):
    a = np.loadtxt(WORK / f'exp/{arm}/poses.txt')
    out = {}
    for r in a:
        T = np.eye(4)
        T[:3] = r[1:].reshape(3, 4)
        out[int(r[0])] = T
    return out


def rot_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))


def evaluate(arm, gt):
    est = load(arm)
    common = [f for f in FRAMES if f in est]
    P = np.array([est[f][:3, 3] for f in common])
    G = np.array([gt[f][:3, 3] for f in common])
    s, R, t = umeyama(P, G, True)
    e_sim = np.linalg.norm(G - (s * P @ R.T + t), axis=1)
    rot = [rot_deg((R @ est[f][:3, :3]).T @ gt[f][:3, :3]) for f in common]
    s1, R1, t1 = umeyama(P, G, False)
    e_se3 = np.linalg.norm(G - (P @ R1.T + t1), axis=1)
    tilt = np.degrees(np.arccos(np.clip((R @ [0, 0, 1])[2], -1, 1)))
    # distortion on the training views only (every 8th held out, the gsplat split, by sorted name)
    return dict(arm=arm, registered=len(common), of=len(FRAMES),
                sim3_scale=float(s), sim3_ate_rmse=float(np.sqrt((e_sim ** 2).mean())),
                sim3_ate_max=float(e_sim.max()), rot_err_max_deg=float(max(rot)),
                rot_err_mean_deg=float(np.mean(rot)),
                se3_ate_rmse=float(np.sqrt((e_se3 ** 2).mean())), se3_ate_max=float(e_se3.max()),
                gravity_tilt_deg=float(tilt))


if __name__ == '__main__':
    gt = load('gt')
    res = [evaluate(a, gt) for a in sys.argv[1:]]
    for r in res:
        print(json.dumps(r))
    (WORK / 'exp/pose_eval.json').write_text(json.dumps(res, indent=1))
