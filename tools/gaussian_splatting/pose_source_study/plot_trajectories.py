"""Top view of every arm's trajectory after one Sim(3) onto GPS/INS, and SfM's local scale.
usage: plot_trajectories.py OUT.png [--ja]   (run from the exp dir; --ja: Japanese labels)"""
import sys

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager as fm  # noqa: E402

from common import FRAMES, umeyama  # noqa: E402
from eval_poses import load  # noqa: E402

JA = '--ja' in sys.argv
if JA:
    fm.fontManager.addfont('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc')  # any CJK font
    plt.rcParams['font.family'] = 'WenQuanYi Zen Hei'
plt.rcParams['axes.unicode_minus'] = False
L = dict(
    gt=('真値（GPS/INS）', 'GPS/INS (reference)'),
    lidar=('LiDAR + IMU（lidar_slam）', 'LiDAR + IMU (lidar_slam)'),
    vislam=('ステレオ + IMU（VI-SLAM）', 'stereo + IMU (visloc-rs VI-SLAM)'),
    sfm_o20=('カメラだけ SfM（マッチ範囲 20 枚）', 'camera-only SfM (overlap 20)'),
    sfm=('カメラだけ SfM（マッチ範囲 10 枚）', 'camera-only SfM (overlap 10)'),
    t1=('各手法の軌跡を最良のスケール・回転で真値に重ねた', 'each trajectory after its best similarity onto GPS/INS'),
    t2=('SfM の局所スケール（12 枚ごとに推定）', 'SfM local scale (fitted on 12-image windows)'),
    xd=('走行距離 [m]', 'distance driven [m]'),
    ys=('局所スケール（m / SfM 単位）', 'local scale (m per SfM unit)'),
    turn=('90° 右折', '90° right turn'),
)


def t(k):
    return L[k][0 if JA else 1]


out = [a for a in sys.argv[1:] if not a.startswith('--')][0]
gt = load('gt')
F = list(FRAMES)
G = np.array([gt[f][:3, 3] for f in F])
dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G, axis=0), axis=1))]
arms = [('lidar', '#257de0'), ('vislam', '#00b894'), ('sfm_o20', '#f47230'), ('sfm', '#ec4647')]
fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 5.2), gridspec_kw=dict(width_ratios=[1.1, 1]))
for ax in (a1, a2):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors='#666')
    ax.grid(color='#eee')
a1.plot(G[:, 0], G[:, 1], color='#191919', lw=3, label=t('gt'))
for k, c in arms:
    e = load(k)
    P = np.array([e[f][:3, 3] for f in F])
    s, R, tr = umeyama(P, G, True)
    Q = s * P @ R.T + tr
    a1.plot(Q[:, 0], Q[:, 1], color=c, lw=2, label=t(k))
    if k.startswith('sfm'):
        sc, d = [], []
        for i in range(0, len(F) - 12, 3):
            s2, _, _ = umeyama(P[i:i + 12], G[i:i + 12], True)
            sc.append(s2)
            d.append(dist[i + 6])
        a2.plot(d, sc, color=c, lw=2, marker='o', ms=4, label=t(k))
a1.set_aspect('equal')
a1.set_xlabel('x [m]')
a1.set_ylabel('y [m]')
a1.set_title(t('t1'), fontsize=12)
a1.legend(fontsize=10, frameon=False, loc='best')
a2.axvspan(dist[60], dist[72], color='#f2a600', alpha=.18)   # frames 122-146: the turn
a2.set_xlabel(t('xd'))
a2.set_ylabel(t('ys'))
a2.set_title(t('t2'), fontsize=12)
a2.legend(fontsize=10, frameon=False, loc='lower right')
yl = a2.get_ylim()
a2.text(dist[72] + 3, yl[0] + 0.93 * (yl[1] - yl[0]), t('turn'), ha='left', color='#666', fontsize=11)
plt.tight_layout()
plt.savefig(out, dpi=110)
