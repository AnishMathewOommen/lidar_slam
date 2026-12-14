"""Ground-truth accuracy of an Oxford Spires store (preregistered, roadmap "Re-optimizing
sessions at the second site, against ground truth").

  spires_ape.py STORE GT_DIR SEQUENCE ... > OUT.json

One SEQUENCE per store session in order; GT_DIR/<sequence>/gt-tum.txt is its ground truth
(a session without one is not scored).
"""
import json
from pathlib import Path
import struct
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lifelong' / 'accuracy'))
from store_ape import umeyama  # noqa: E402

MAGIC = b'LSSUBMAP'


def submap_stamps(directory):
    """The stamp of every submap in a session's submaps.bin (graph_based_slam map_store.cpp)."""
    data = (Path(directory) / 'submaps.bin').read_bytes()
    if data[:8] != MAGIC or struct.unpack_from('<I', data, 8)[0] != 1:
        raise ValueError(f'{directory}: not a version 1 submaps.bin')
    at = 8 + 4 + 1 + 8 + 8 + 8
    count = struct.unpack_from('<Q', data, at)[0]
    at += 8
    stamps = []

    def skip_bytes(at):
        size = struct.unpack_from('<Q', data, at)[0]
        return at + 8 + size

    for _ in range(count):
        stamps.append(struct.unpack_from('<d', data, at)[0])
        at += 8 + 2 * 12 * 8 + 4 + 4
        at = skip_bytes(at)              # frame_id
        at += 4 + 4
        fields = struct.unpack_from('<I', data, at)[0]
        at += 4
        for _ in range(fields):
            at = skip_bytes(at) + 4 + 1 + 4
        at += 1 + 4 + 4 + 1 + 8
        at = skip_bytes(at)              # compressed
        at = skip_bytes(at)              # data
    if at != len(data):
        raise ValueError(f'{directory}: trailing bytes')
    return np.array(stamps)


def collect(store, gt_dir, sequences):
    from lidarslam.height_check import submap_poses
    entries = store.sessions
    if len(entries) != len(sequences):
        raise ValueError('one sequence per store session')
    dirs = [store.session_dir(e['id']) for e in entries]
    placed = submap_poses(dirs, [np.asarray(e.get('store_from_session', np.eye(4))) for e in entries])
    data = {}
    for entry, directory, poses, sequence in zip(entries, dirs, placed, sequences):
        if not (Path(gt_dir) / sequence / 'gt-tum.txt').is_file():
            continue  # no published ground truth: not scored
        stamps = submap_stamps(directory)
        if len(stamps) != len(poses):
            raise ValueError(f'{directory}: {len(stamps)} stamps for {len(poses)} poses')
        gt = np.loadtxt(Path(gt_dir) / sequence / 'gt-tum.txt', comments='#')
        gt = gt[np.argsort(gt[:, 0])]
        inside = (stamps >= gt[0, 0]) & (stamps <= gt[-1, 0])
        truth = np.stack([np.interp(stamps[inside], gt[:, 0], gt[:, c]) for c in (1, 2, 3)], 1)
        data[entry['id']] = {'sequence': sequence, 'index': np.flatnonzero(inside),
                             'store': poses[inside, :3, 3], 'truth': truth,
                             'submaps': int(len(poses)), 'with_truth': int(inside.sum())}
    return data


def transform(data):
    return umeyama(np.concatenate([v['store'] for v in data.values()]),
                   np.concatenate([v['truth'] for v in data.values()]))


def horizontal_rmse(positions, truth, rotation, translation):
    error = (positions @ rotation.T + translation - truth)[:, :2]
    return round(float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))), 4)


def main():
    from lidarslam.store import Store
    data = collect(Store.open(sys.argv[1]), sys.argv[2], sys.argv[3:])
    rotation, translation = transform(data)
    print(json.dumps({sid: {'sequence': v['sequence'], 'with_truth': v['with_truth'],
                            'horizontal_rmse_m': horizontal_rmse(v['store'], v['truth'], rotation,
                                                                 translation)}
                      for sid, v in data.items()}, indent=1))


if __name__ == '__main__':
    main()
