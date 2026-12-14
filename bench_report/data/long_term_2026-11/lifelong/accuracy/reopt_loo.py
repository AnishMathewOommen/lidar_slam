"""Re-optimize each session of store E against the other sessions, after the fact
(preregistered, roadmap "Re-optimizing each session against the others, after the fact").

  reopt_loo.py STORE BENCH OUT.json [WORK_DIR]

Writes OUT.json (per session: kept observations, horizontal RMSE before and after, with E's
store-to-truth transform) and, in WORK_DIR, each session's re-optimized poses (<id>.npy).
"""
import json
import multiprocessing
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from store_ape import collect, umeyama  # noqa: E402

STRIDE = 3
MAX_OFFSET_M = 1.0
MAX_YAW_DEG = 3.0
MIN_OBSERVATIONS = 30
_SHARED = {}


def _yaw(a, b):
    d = np.arctan2(a[1, 0], a[0, 0]) - np.arctan2(b[1, 0], b[0, 0])
    return abs(np.degrees(np.arctan2(np.sin(d), np.cos(d))))


def _matcher(directory, transform):
    from lidarslam import _core
    from lidarslam.relocalization import tracked_poses
    data = np.load(Path(directory) / 'keyframe_windows.npz', allow_pickle=False)
    return _core.StoreRelocalizer([directory], [transform], [{}], [tracked_poses(directory)],
                                  [sorted(int(k) for k in data.files)],
                                  lambda session, submap: data[str(submap)])


def _init(shared):
    _SHARED.update(shared)


def _session(k):
    dirs, transforms, placed, work = (_SHARED[key] for key in ('dirs', 'transforms', 'placed', 'work'))
    out = Path(work) / f'{k:04d}.npy'
    stats = Path(work) / f'{k:04d}.json'
    if out.is_file() and stats.is_file():
        return json.loads(stats.read_text())
    windows = np.load(Path(dirs[k]) / 'keyframe_windows.npz', allow_pickle=False)
    poses = placed[k]
    queries = [(i, windows[str(i)]) for i in range(0, len(poses), STRIDE) if str(i) in windows.files]
    observations, tried, offsets = [], 0, []
    # One other session at a time, released after: a matcher keeps every keyframe it has read,
    # and all nineteen at once do not fit in memory.
    for o in range(len(dirs)):
        if o == k:
            continue
        matcher = _matcher(dirs[o], transforms[o])
        for i, points in queries:
            tried += 1
            result = matcher.match_with_reference(points, poses[i])
            if result is None:
                continue
            proposal = np.asarray(result[1])
            offset = float(np.linalg.norm(proposal[:3, 3] - poses[i][:3, 3]))
            if offset <= MAX_OFFSET_M and _yaw(proposal, poses[i]) <= MAX_YAW_DEG:
                observations.append((i, None, proposal))
                offsets.append(offset)
        del matcher
    result = {'session': f'{k:04d}', 'tried': tried, 'kept': len(observations),
              'median_offset_m': round(float(np.median(offsets)), 4) if offsets else None}
    if observations:
        solver = _matcher(dirs[k], transforms[k])
        optimized, _ = solver.optimize_tracking(list(poses), np.eye(4), observations)
        np.save(out, np.array([np.asarray(p) for p in optimized]), allow_pickle=False)
    else:
        np.save(out, poses, allow_pickle=False)
    stats.write_text(json.dumps(result))
    print(json.dumps(result), flush=True)
    return result


def main(store_path, bench, out, work=None):
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store
    store = Store.open(store_path)
    entries = store.sessions
    dirs = [str(store.session_dir(e['id'])) for e in entries]
    transforms = [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float) for e in entries]
    placed = submap_poses(dirs, transforms)
    work = Path(work or Path(out).with_suffix('.d'))
    work.mkdir(parents=True, exist_ok=True)
    shared = dict(dirs=dirs, transforms=transforms, placed=placed, work=str(work))
    # spawn, not fork: the parent's native threads (submap_poses) deadlock forked workers.
    with multiprocessing.get_context('spawn').Pool(4, initializer=_init, initargs=(shared,)) as pool:
        stats = pool.map(_session, range(len(dirs)), chunksize=1)

    data = collect(store, Path(bench))
    rotation, translation = umeyama(np.concatenate([v['store'] for v in data.values()]),
                                    np.concatenate([v['truth'] for v in data.values()]))
    rms = lambda e: round(float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), 4)
    after = {}
    report = {'sessions': []}
    for k, (sid, v) in enumerate(data.items()):
        new = np.load(work / f'{sid}.npy')[v['index'], :3, 3]
        after[sid] = new
        before_h = rms((v['store'] @ rotation.T + translation - v['truth'])[:, :2])
        after_h = rms((new @ rotation.T + translation - v['truth'])[:, :2])
        report['sessions'].append({**stats[k], 'day': v['day'], 'horizontal_rmse_before_m': before_h,
                                   'horizontal_rmse_after_m': after_h})
    r2, t2 = umeyama(np.concatenate(list(after.values())),
                     np.concatenate([v['truth'] for v in data.values()]))
    refit = [rms((after[sid] @ r2.T + t2 - v['truth'])[:, :2]) for sid, v in data.items()]
    before = [s['horizontal_rmse_before_m'] for s in report['sessions']]
    now = [s['horizontal_rmse_after_m'] for s in report['sessions']]
    median_before, median_after = float(np.median(before)), float(np.median(now))
    rise = max(a - b for a, b in zip(now, before))
    report['rule'] = {
        'min_kept': min(s['kept'] for s in report['sessions']),
        'median_before_m': round(median_before, 4), 'median_after_m': round(median_after, 4),
        'change': round(median_after / median_before - 1, 4), 'max_rise_m': round(rise, 4),
        'median_after_refit_m': round(float(np.median(refit)), 4),
        'holds': bool(min(s['kept'] for s in report['sessions']) >= MIN_OBSERVATIONS and
                      median_after <= 0.9 * median_before and rise <= 0.10)}
    json.dump(report, open(out, 'w'), indent=1)
    print(json.dumps(report['rule']))


if __name__ == '__main__':
    main(*sys.argv[1:5])
