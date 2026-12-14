"""Why the height check refused Christ Church 03 (development, roadmap).

  height_levels.py STORE SESSION_ID > OUT.json

STORE is the Christ Church store of oxford_chain.sh; SESSION_ID is the refused session, whose
files stay in STORE/sessions with its corrected submap poses (store_submap_poses.npy). For each
compared submap of that session (at least three stored submap positions within 1.5 m, XY, as the
height check compares them) it reports its height minus the median of those stored heights, as
the check does, and minus the nearest of them. It also reports how often the stored submaps
themselves span more than 2 m in height within 1.5 m. No ground truth is read.
"""

from __future__ import annotations

import json
import sys

import numpy as np
from scipy.spatial import cKDTree


def main() -> int:
    from lidarslam.height_check import HeightReference, submap_poses
    from lidarslam.store import Store

    store = Store.open(sys.argv[1])
    sessions = store.sessions
    poses = submap_poses([store.session_dir(e['id']) for e in sessions],
                         [np.asarray(e.get('store_from_session', np.eye(4))) for e in sessions])
    reference = np.concatenate([p[:, :3, 3] for p in poses])
    tree = cKDTree(reference[:, :2])
    spans = [np.ptp(reference[n, 2]) for n in tree.query_ball_point(reference[:, :2], 1.5)
             if len(n) >= 3]
    update = submap_poses([store.session_dir(sys.argv[2])], [np.eye(4)])[0][:, :3, 3]
    median_dz, index = HeightReference(reference).differences(update, with_index=True)
    rows, nearest = [], []
    for dz, i in zip(median_dz.tolist(), index.tolist()):
        z = reference[tree.query_ball_point(update[i, :2], 1.5), 2]
        near = float(update[i, 2] - z[np.argmin(np.abs(z - update[i, 2]))])
        nearest.append(near)
        rows.append({'submap': i, 'z_m': round(float(update[i, 2]), 2),
                     'dz_median_m': round(dz, 3), 'dz_nearest_m': round(near, 3),
                     'stored_z_m': [round(float(v), 2) for v in np.sort(z)]})
    out = {
        'stored_sessions': [e['id'] for e in sessions],
        'stored_neighbourhoods': len(spans),
        'stored_neighbourhoods_spanning_over_2m': int(np.sum(np.array(spans) > 2.0)),
        'compared_submaps': len(rows),
        'p95_abs_dz_median_m': round(float(np.percentile(np.abs(median_dz), 95)), 3),
        'p95_abs_dz_nearest_m': round(float(np.percentile(np.abs(nearest), 95)), 3),
        'over_1p5m_median': int(np.sum(np.abs(median_dz) > 1.5)),
        'over_1p5m_nearest': int(np.sum(np.abs(np.array(nearest)) > 1.5)),
        'submaps': rows,
    }
    print(json.dumps(out, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
