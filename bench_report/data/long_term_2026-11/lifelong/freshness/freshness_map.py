"""How fresh is each part of a long-term map? (development, roadmap)

  freshness_map.py STORE OUT_DIR [--frames]

For every 0.5 m cell (XY) of the store's map, the last session that has points there is when the
cell was last observed. Writes OUT_DIR/freshness.json: for each committed session, as of its
start (before it is added) and after it, the map area and the share of it last observed more
than 30, 90, 180 and 365 days before. With --frames, also PNG frames of the map coloured by days
since last observed, at 60 dates from the first session to the last, for an animation. No ground
truth is read.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import sys

import numpy as np

CELL_M = 0.5
AGES = (30, 90, 180, 365)


def main() -> int:
    from lidarslam.height_check import submap_poses
    from lidarslam.store import Store

    store = Store.open(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    sessions = store.sessions
    days = np.array([e['first_stamp_sec'] for e in sessions]) / 86400.0
    points = store.points()
    cells = np.floor(points['xyz'][:, :2] / CELL_M).astype(np.int64)
    origin = cells.min(0)
    cells -= origin
    width = int(cells[:, 0].max()) + 1
    key = cells[:, 1] * width + cells[:, 0]
    per_session = [np.unique(key[points['session'] == i]) for i in range(len(sessions))]
    del points, cells, key
    height = int(max(c.max() for c in per_session) // width) + 1
    last = np.full(width * height, -np.inf)

    def shares(as_of):
        seen = np.isfinite(last)
        age = as_of - last[seen]
        return {'area_m2': round(float(seen.sum() * CELL_M * CELL_M)),
                **{f'over_{a}_days': round(float(np.mean(age > a)), 4) for a in AGES}}

    report = []
    frames = []
    stamps = np.linspace(days[0], days[-1], 60) if '--frames' in sys.argv else []
    order = np.argsort(days)
    timeline = sorted([(d, 'session', i) for i, d in zip(order, days[order])] +
                      [(d, 'frame', j) for j, d in enumerate(stamps)], key=lambda x: (x[0], x[1] == 'frame'))
    for when, kind, i in timeline:
        if kind == 'session':
            before = shares(days[i]) if np.isfinite(last).any() else None
            last[per_session[i]] = days[i]
            report.append({'session': sessions[i]['id'],
                           'date': datetime.fromtimestamp(days[i] * 86400, timezone.utc).date().isoformat(),
                           'before': before, 'after': shares(days[i])})
        else:
            frames.append((when, last.copy()))
    (out / 'freshness.json').write_text(json.dumps(
        {'cell_m': CELL_M, 'grid': [width, height], 'origin_cell': origin.tolist(), 'sessions': report},
        indent=1))
    if frames:
        positions = submap_poses([store.session_dir(e['id']) for e in sessions],
                                 [np.asarray(e.get('store_from_session', np.eye(4)), dtype=float)
                                  for e in sessions])
        np.savez_compressed(out / 'frames.npz', width=width, height=height,
                            origin=origin, cell=CELL_M, days=days,
                            stamps=np.array([f[0] for f in frames]),
                            last=np.array([f[1] for f in frames], dtype=np.float32),
                            paths=np.array([p[:, :2, 3] for p in positions], dtype=object))
    print(json.dumps(report[-1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
