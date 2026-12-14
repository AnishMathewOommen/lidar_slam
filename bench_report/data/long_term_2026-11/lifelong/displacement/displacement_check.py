"""The preregistered check of surface displacement (roadmap, "Surface displacement between
sessions").

  displacement_check.py POINTS_DIR OUT.json [FROM TO]

POINTS_DIR holds each session's store-frame points of store E as <id>.npy (float32 x y z).
1. The unaltered pair FROM -> TO (by default 0016 (2012-11-16) -> 0017 (2012-11-17), the first
   check; the second check, with tile-wise ICP, runs 0002 (2012-02-02) -> 0003 (2012-02-05)).
2. The same pair with 12 patches of TO moved: centres drawn (seed 0) among the surface cores
   of run 1, at least 20 m apart; every 0017 point within 3 m of a centre is moved along the
   centre's normal by +-0.10, +-0.20 and +-0.50 m (two patches each). A patch's recovered
   displacement is the median, over the cores within 1.5 m of its centre, of the altered run's
   displacement minus the unaltered run's.
3. 0000 (2012-01-15) -> 0019 (2013-02-23), reported only.
No ground truth is read.
"""

import json
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

SHIFTS = [0.10, -0.10, 0.20, -0.20, 0.50, -0.50] * 2


def main() -> int:
    from lidarslam import displacement as d

    root, out = sys.argv[1], sys.argv[2]
    load = lambda sid: np.load(f'{root}/{sid}.npy').astype(np.float64)
    pair = sys.argv[3:5] or ['0016', '0017']
    a, b = load(pair[0]), load(pair[1])
    report = {'pair': pair}
    start = time.time()
    base = d.displacement(a, b)
    report['unaltered'] = {**{k: v for k, v in d.summarize(base).items() if k != 'cells'},
                           'seconds': round(time.time() - start)}
    rng = np.random.default_rng(0)
    centres, normals = [], []
    for i in rng.permutation(len(base['cores'])):
        c = base['cores'][i]
        if all(np.linalg.norm(c - other) >= 20 for other in centres):
            centres.append(c)
            normals.append(base['normals'][i])
        if len(centres) == len(SHIFTS):
            break
    moved = b.copy()
    for c, n, s in zip(centres, normals, SHIFTS):
        near = np.linalg.norm(moved - c, axis=1) <= 3.0
        moved[near] += s * n
    altered = d.displacement(a, moved)
    index = {tuple(np.round(c, 4)): i for i, c in enumerate(base['cores'])}
    tree = cKDTree(altered['cores'])
    patches = []
    for c, n, s in zip(centres, normals, SHIFTS):
        near = tree.query_ball_point(c, 1.5)
        pairs = [(j, index.get(tuple(np.round(altered['cores'][j], 4)))) for j in near]
        pairs = [(j, k) for j, k in pairs if k is not None]
        diff = [altered['distance'][j] - base['distance'][k] for j, k in pairs]
        patches.append({'centre': [round(float(v), 2) for v in c],
                        'normal_z': round(float(n[2]), 2), 'shift_m': s, 'cores': len(pairs),
                        'recovered_m': round(float(np.median(diff)), 4) if diff else None,
                        'significant_share': round(float(np.mean(
                            [altered['significant'][j] for j, _ in pairs])), 3) if pairs else None,
                        'median_lod_m': round(float(np.median(
                            [altered['lod'][j] for j, _ in pairs])), 4) if pairs else None})
    report['patches'] = patches
    ok_recovery = sum(p['recovered_m'] is not None and abs(p['recovered_m'] - p['shift_m']) <= 0.03
                      for p in patches)
    big = [p for p in patches if abs(p['shift_m']) >= 0.20]
    report['rule'] = {
        'a_unaltered_significant_share': report['unaltered']['significant_share'],
        'a_holds': report['unaltered']['significant_share'] <= 0.10,
        'b_patches_recovered_within_3cm': ok_recovery,
        'b_holds': ok_recovery >= 10,
        'c_big_patches_detected_80pct': sum((p['significant_share'] or 0) >= 0.8 for p in big),
        'c_holds': all((p['significant_share'] or 0) >= 0.8 for p in big),
    }
    report['rule']['holds'] = report['rule']['a_holds'] and report['rule']['b_holds'] and report['rule']['c_holds']
    start = time.time()
    year = d.displacement(load('0000'), load('0019'))
    summary = d.summarize(year)
    report['year'] = {**{k: v for k, v in summary.items() if k != 'cells'},
                      'seconds': round(time.time() - start)}
    np.savez_compressed(out.replace('.json', '_year.npz'), cores=year['cores'],
                        distance=year['distance'], significant=year['significant'],
                        lod=year['lod'], normals=year['normals'])
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print(json.dumps(report['rule'], indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
