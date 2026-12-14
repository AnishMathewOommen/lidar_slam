"""The preregistered check of displacement volumes (roadmap, "Volumes from surface displacement").

  volume_check.py POINTS_DIR OUT.json FROM TO

POINTS_DIR holds each session's store-frame points of store E as <id>.npy. Run 1: FROM -> TO as
recorded. Run 2: the same with 8 ground patches of TO raised or lowered by +-0.15, +-0.30,
+-0.50 and +-1.00 m: 6 m x 6 m squares centred on up-facing cores of run 1 (drawn with seed 0,
at least 20 m apart, each with up-facing cores of run 1 in at least 80% of its 0.5 m plan
squares and bare: at least 90% of each session's points in it within 0.5 m of the centre core's
height); every TO point in the square within 0.5 m (vertically) of the centre core's height is
moved vertically. A patch's estimated volume is the volume the method reports within 1 m of the
square (the cylinders blur its edges outwards) in run 2 minus that in run 1; its true volume is 36 m^2 times the height. Also reported: the
same with every displacement counted, significant or not. No ground truth is read.
"""

import json
import sys

import numpy as np

HEIGHTS = [0.15, -0.15, 0.30, -0.30, 0.50, -0.50, 1.00, -1.00]
HALF = 3.0
BARE = 0.9
MARGIN = 1.0  # the volume is summed this far around the square: the cylinders blur its edges
SPACING = 20.0


def volume_in(result, d_module, centre, significant_only=True):
    """The method's volume (lidarslam.displacement.volume_squares) inside the square around
    ``centre``."""
    total = 0.0
    for (sx, sy), d in d_module.volume_squares(result, significant_only).items():
        x, y = (sx + 0.5) * d_module.CORE_SPACING_M, (sy + 0.5) * d_module.CORE_SPACING_M
        if abs(x - centre[0]) <= HALF + MARGIN and abs(y - centre[1]) <= HALF + MARGIN:
            total += d * d_module.CORE_SPACING_M ** 2
    return total


def bare(points, centre):
    """The share of a session's points in the square within 0.5 m of the centre's height: a
    patch must be bare ground in both sessions, or the points left unmoved (a parked car, a
    bench) make its true volume wrong."""
    sel = (np.abs(points[:, 0] - centre[0]) <= HALF) & (np.abs(points[:, 1] - centre[1]) <= HALF)
    return float(np.mean(np.abs(points[sel, 2] - centre[2]) <= 0.5)) if sel.any() else 0.0


def coverage(result, d_module, centre):
    up = result['normals'][:, 2] > d_module.UP_Z
    cores = result['cores'][up]
    inside = (np.abs(cores[:, 0] - centre[0]) <= HALF) & (np.abs(cores[:, 1] - centre[1]) <= HALF)
    squares = {(int(np.floor(c[0] / d_module.CORE_SPACING_M)), int(np.floor(c[1] / d_module.CORE_SPACING_M)))
               for c in cores[inside]}
    return len(squares) / (2 * HALF / d_module.CORE_SPACING_M) ** 2


def main() -> int:
    from lidarslam import displacement as d

    root, out, a_id, b_id = sys.argv[1:5]
    a = np.load(f'{root}/{a_id}.npy').astype(np.float64)
    b = np.load(f'{root}/{b_id}.npy').astype(np.float64)
    base = d.displacement(a, b)
    up = np.where(base['normals'][:, 2] > d.UP_Z)[0]
    rng = np.random.default_rng(0)
    centres = []
    for i in rng.permutation(up):
        c = base['cores'][i]
        if any(np.linalg.norm(c[:2] - o[:2]) < SPACING for o in centres):
            continue
        if coverage(base, d, c) >= 0.8 and bare(a, c) >= BARE and bare(b, c) >= BARE:
            centres.append(c)
        if len(centres) == len(HEIGHTS):
            break
    moved = b.copy()
    for c, h in zip(centres, HEIGHTS):
        sel = ((np.abs(moved[:, 0] - c[0]) <= HALF) & (np.abs(moved[:, 1] - c[1]) <= HALF)
               & (np.abs(moved[:, 2] - c[2]) <= 0.5))
        moved[sel, 2] += h
    altered = d.displacement(a, moved)
    patches = []
    for c, h in zip(centres, HEIGHTS):
        truth = (2 * HALF) ** 2 * h
        est = volume_in(altered, d, c) - volume_in(base, d, c)
        est_all = volume_in(altered, d, c, False) - volume_in(base, d, c, False)
        patches.append({'centre': [round(float(v), 2) for v in c], 'height_m': h,
                        'true_m3': round(truth, 2), 'estimated_m3': round(est, 2),
                        'error_share': round((est - truth) / truth, 3),
                        'estimated_all_m3': round(est_all, 2),
                        'error_share_all': round((est_all - truth) / truth, 3),
                        'coverage': round(coverage(base, d, c), 3)})
    big = [p for p in patches if abs(p['height_m']) >= 0.30]
    within = int(sum(abs(p['error_share']) <= 0.15 for p in big))
    report = {'pair': [a_id, b_id], 'patches': patches,
              'unaltered': {k: v for k, v in d.summarize(base).items() if k != 'cells'},
              'rule': {'patches_at_least_0_30m': len(big), 'within_15pct': within,
                       'holds': bool(within >= 5)}}
    with open(out, 'w') as f:
        json.dump(report, f, indent=1, default=float)
    print(json.dumps(report['rule']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
