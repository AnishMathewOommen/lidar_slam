"""Points and paths for the map-server animation (development, roadmap).

  prepare_render.py SERVED_STORE OUT.npz

From the served store of map_server_run.sh: the 15 base sessions' kept points (0.5 m voxels) and,
for each robot session (0015-0017), its points (0.3 m voxels) with their submap index and its
submap positions, all in the store frame.
"""

import sys

import numpy as np


def voxel(points, leaf, *extra):
    _, keep = np.unique(np.floor(points / leaf).astype(np.int64), axis=0, return_index=True)
    keep = np.sort(keep)
    return (points[keep], *[e[keep] for e in extra])


def main() -> int:
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store

    store = Store.open(sys.argv[1])
    sessions = store.sessions
    points = store.points()
    xyz, session, submap, state = points['xyz'], points['session'], points['submap'], points['state']
    base = voxel(xyz[(session < 15) & (state == 0)].astype(np.float64), 0.5)[0]
    poses = submap_poses([store.session_dir(e['id']) for e in sessions],
                         [np.asarray(e.get('store_from_session', np.eye(4))) for e in sessions])
    out = {'base': base.astype(np.float32)}
    for k in (15, 16, 17):
        mine = session == k
        p, s = voxel(xyz[mine].astype(np.float64), 0.3, submap[mine])
        out[f'points_{k}'] = p.astype(np.float32)
        out[f'submap_{k}'] = s.astype(np.int32)
        out[f'path_{k}'] = poses[k][:, :3, 3].astype(np.float32)
    np.savez_compressed(sys.argv[2], **out)
    print({k: v.shape for k, v in out.items()})
    return 0


if __name__ == '__main__':
    sys.exit(main())
