"""Does the kept map localize later drives better than the first map? (development, roadmap)

  localization_eval.py STORE WORK NDT_EVAL OUT.jsonl [K ...]

STORE is the 20-session NCLT store (stores/lifelong_trace, E); NDT_EVAL is ndt_eval.cpp built
with PCL. For each session k = 2..19 of STORE (or the K given), two maps:

- A: session 0000 alone (the first map);
- B: sessions 0000..k-1 (so B is A for k = 1, which is only a smoke test) as the store exports them before session k is added (their points less
  the removals their change evidence decided), read from a copy of STORE's index cut after k
  sessions (WORK/cut_k, the session directories linked).

Session k is in neither. Its submaps within 5 m (XY) of a submap position of 0000 (so A covers
them) are the scans, at the store's submap poses, downsampled to 0.5 m voxels; the maps are
downsampled to 0.2 m voxels. Each scan is registered to A and to B with ndt_eval from its store
pose perturbed by a fixed draw (x and y uniform in +-1 m, yaw in +-5 degrees, seed k, the same for
both maps), NDT resolution 2.0 m, step 0.1, epsilon 0.001, 30 iterations. One JSON line per session: per-submap inlier fractions (scan points within 0.3 m of
a map point at the NDT result), NDT transformation probabilities and the distance of the NDT
result from the store pose, for A and B. Resumable per session. No ground truth is read.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import struct
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree

MAP_LEAF_M, SCAN_LEAF_M, COVER_M = 0.2, 0.5, 5.0
# resolution, step, transformation epsilon, iterations. Autoware's 0.01 epsilon stops PCL's NDT
# after one iteration; 0.001 was chosen on session 0001 (k = 1, B = A, not scored).
NDT = ['2.0', '0.1', '0.001', '30']


def voxel(points: np.ndarray, leaf: float) -> np.ndarray:
    _, keep = np.unique(np.floor(points / leaf).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(keep)]


def cut_store(store_dir: Path, work: Path, k: int) -> Path:
    cut = work / f'cut_{k}'
    if not (cut / 'store.json').is_file():
        cut.mkdir(parents=True, exist_ok=True)
        index = json.loads((store_dir / 'store.json').read_text())
        index['sessions'] = index['sessions'][:k]
        (cut / 'sessions').mkdir(exist_ok=True)
        for entry in index['sessions']:
            link = cut / 'sessions' / entry['id']
            if not link.exists():
                os.symlink((store_dir / 'sessions' / entry['id']).resolve(), link)
        (cut / 'store.json.tmp').write_text(json.dumps(index))
        os.replace(cut / 'store.json.tmp', cut / 'store.json')
    return cut


def map_file(store_dir: Path, work: Path, k: int) -> Path:
    from lidarslam.store import Store

    path = work / f'map_{k}.bin'
    if not path.is_file():
        points = Store.open(cut_store(store_dir, work, k)).points()
        kept = points['xyz'][points['state'] == 0].astype(np.float64)
        voxel(kept, MAP_LEAF_M).astype(np.float32).tofile(str(path) + '.tmp')
        os.replace(str(path) + '.tmp', path)
    return path


def perturbation(k: int, n: int) -> np.ndarray:
    rng = np.random.default_rng(k)
    return np.c_[rng.uniform(-1, 1, n), rng.uniform(-1, 1, n), np.radians(rng.uniform(-5, 5, n))]


def run(ndt: str, map_path: Path, jobs: Path, out: Path) -> np.ndarray:
    subprocess.run([ndt, str(map_path), str(jobs), str(out), *NDT], check=True)
    return np.loadtxt(out, delimiter=',', ndmin=2)


def main() -> int:
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store

    store_dir, work, ndt, out_path = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4])
    work.mkdir(parents=True, exist_ok=True)
    store = Store.open(store_dir)
    sessions = store.sessions
    done = set()
    if out_path.is_file():
        done = {json.loads(line)['session'] for line in out_path.read_text().splitlines() if line}
    poses = submap_poses([store.session_dir(e['id']) for e in sessions],
                         [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float)
                          for e in sessions])
    first = cKDTree(poses[0][:, :2, 3])
    points = None
    map_a = map_file(store_dir, work, 1)
    for k in ([int(v) for v in sys.argv[5:]] or range(2, len(sessions))):
        if sessions[k]['id'] in done:
            continue
        if points is None:
            points = store.points()
        covered = np.where(first.query(poses[k][:, :2, 3])[0] <= COVER_M)[0]
        mine = points['session'] == k
        xyz, submap = points['xyz'][mine].astype(np.float64), points['submap'][mine]
        delta = perturbation(k, len(covered))
        jobs = work / f'jobs_{k}.bin'
        ids = []
        with open(jobs, 'wb') as f:
            for j, s in enumerate(covered):
                pose = poses[k][s]
                world = xyz[submap == s]
                if len(world) < 100:
                    continue
                local = (world - pose[:3, 3]) @ pose[:3, :3]
                local = voxel(local, SCAN_LEAF_M)
                dx, dy, dyaw = delta[j]
                c, si = np.cos(dyaw), np.sin(dyaw)
                guess = pose.copy()
                guess[:3, :3] = np.array([[c, -si, 0], [si, c, 0], [0, 0, 1]]) @ pose[:3, :3]
                guess[:2, 3] += (dx, dy)
                f.write(struct.pack('<II', int(s), len(local)))
                f.write(guess.astype('<f8').tobytes())
                f.write(local.astype('<f4').tobytes())
                ids.append(int(s))
        record = {'session': sessions[k]['id'], 'first_stamp_sec': sessions[k]['first_stamp_sec'],
                  'submaps': int(len(poses[k])), 'covered': len(ids)}
        for name, map_path in (('A', map_a), ('B', map_file(store_dir, work, k))):
            rows = run(ndt, map_path, jobs, work / f'out_{name}_{k}.csv')
            result = rows[:, 5:21].reshape(-1, 4, 4)
            reference = poses[k][rows[:, 0].astype(int)]
            record[name] = {
                'map_points': int(map_path.stat().st_size // 12),
                'inlier_fraction': [round(float(v), 4) for v in rows[:, 4]],
                'transformation_probability': [round(float(v), 4) for v in rows[:, 3]],
                'converged': int(rows[:, 1].sum()),
                'distance_from_store_pose_m': [round(float(v), 3) for v in
                                               np.linalg.norm(result[:, :3, 3] - reference[:, :3, 3], axis=1)],
            }
        with out_path.open('a') as f:
            f.write(json.dumps(record) + '\n')
        print(record['session'], record['covered'],
              np.median(record['A']['inlier_fraction'] or [np.nan]),
              np.median(record['B']['inlier_fraction'] or [np.nan]), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
