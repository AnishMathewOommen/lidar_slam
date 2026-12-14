"""How well each session of a long-term store lines up with the map (development, roadmap).

  misalignment.py POINTS_DIR OUT.jsonl

POINTS_DIR holds each session's store-frame points of the store as <id>.npy (sessions 0000 ..
0019 of store E). For each session k >= 1, lidarslam.displacement.realign fits one rigid
transform per 30 m tile (point-to-plane ICP on surface points, Huber 0.03 m) moving session k
onto a reference:

- ``first``: session 0000 alone (how far k has drifted from the first map, where they overlap);
- ``store``: sessions 0000 .. k-1 together (what k was placed against when it was committed).

Per tile it reports the transform's translation at the tile centre, horizontal and vertical, and
its rotation. One JSON line per session and reference with the median and 95th percentile over
the tiles with enough surface points in both. No ground truth is read.
"""

import json
import sys

import numpy as np


def main() -> int:
    from lidarslam import displacement as d

    root, out_path = sys.argv[1], sys.argv[2]
    ids = [f'{k:04d}' for k in range(20)]
    cache = {}

    def load(sid):
        if sid not in cache:
            cache[sid] = d._voxel(np.load(f'{root}/{sid}.npy').astype(np.float64), 0.2)
        return cache[sid]

    done = set()
    try:
        done = {(json.loads(l)['session'], json.loads(l)['reference'])
                for l in open(out_path) if l.strip()}
    except FileNotFoundError:
        pass
    for k in range(1, 20):
        for reference in ('first', 'store'):
            if (ids[k], reference) in done:
                continue
            target = load('0000') if reference == 'first' else np.concatenate(
                [load(i) for i in ids[:k]])
            moved, transforms = d.realign(target, load(ids[k]))
            rows = []
            for entry in transforms:
                t = np.asarray(entry['transform'])
                centre = np.r_[(np.asarray(entry['tile']) + 0.5) * d.ICP_TILE_M, 0.0]
                centre[2] = np.median(load(ids[k])[:, 2])
                shift = t[:3, :3] @ centre + t[:3, 3] - centre
                angle = np.degrees(np.arccos(np.clip((np.trace(t[:3, :3]) - 1) / 2, -1, 1)))
                rows.append((np.linalg.norm(shift[:2]), abs(shift[2]), angle))
            rows = np.array(rows) if rows else np.zeros((0, 3))
            stat = lambda c: ([round(float(v), 4) for v in np.percentile(rows[:, c], [50, 95])]
                              if len(rows) else None)
            record = {'session': ids[k], 'reference': reference, 'tiles': int(len(rows)),
                      'horizontal_m_p50_p95': stat(0), 'vertical_m_p50_p95': stat(1),
                      'rotation_deg_p50_p95': stat(2)}
            with open(out_path, 'a') as f:
                f.write(json.dumps(record) + '\n')
            print(record, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
