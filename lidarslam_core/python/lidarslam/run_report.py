"""What may have gone wrong while mapping, from the odometry's outputs.

The same rules as the browser app's run report (``docs/demo/run_diagnostics.js``):

* ``gap``: no LiDAR output for more than max(0.5 s, 5 x the usual spacing);
* ``jump``: a step more than 4 x the median step around it plus 0.5 m (and over 1 m), or a turn
  of more than 0.5 rad between two outputs;
* ``weak_geometry``: for at least 0.5 s the odometry's speed estimate says the sensor moved but
  its position moved less than 0.3 of that over 0.5 s windows: a long corridor, tunnel or open
  field, where RKO-LIO's point-to-point ICP holds the position still and the map comes out too
  short.

On the MID-360 demo clips the report is empty: the moved / expected distance stays >= 0.48 there
(0.97 at the 1st percentile), against 0.05-0.3 in a featureless corridor.
"""

from __future__ import annotations

import math
from statistics import median
from typing import Any, Sequence

STILL_RATIO = 0.3
STILL_WINDOW = 5
STILL_MIN_EXPECTED_M = 0.5
WEAK_MIN_SECONDS = 0.5
GAP_MIN_SECONDS = 0.5
JUMP_MIN_M = 1.0
JUMP_FACTOR = 4
TURN_JUMP_RAD = 0.5

MESSAGES = {
    'gap': 'data is missing for {seconds:.1f} s at {at:.1f} s; the map may have a step there '
           '(check the recording did not drop messages)',
    'jump': 'the position jumped by {metres:.1f} m (turned {degrees:.0f} deg) at {at:.1f} s; the '
            'odometry probably lost track there',
    'weak_geometry': 'for {seconds:.1f} s from {at:.1f} s the scans could not tell how far the '
                     'sensor moved (corridor, tunnel or open area); the map is probably too short there',
}


def analyze(times: Sequence[float], positions: Sequence[Sequence[float]],
            quaternions: Sequence[Sequence[float]] | None, speeds: Sequence[float]) -> list[dict[str, Any]]:
    """Return the issues ``[{'kind', 'start', 'end', 'frame', 'params'}]`` in time order.

    Times in seconds, positions [x, y, z], quaternions [x, y, z, w], speeds the odometry's speed
    estimates (m/s).
    """
    n = len(times)
    issues: list[dict[str, Any]] = []
    if n < 2:
        return issues
    spacing = median(times[i] - times[i - 1] for i in range(1, n))
    gap_limit = max(GAP_MIN_SECONDS, 5 * spacing)

    for i in range(1, n):
        dt = times[i] - times[i - 1]
        if dt > gap_limit:
            issues.append({'kind': 'gap', 'start': times[i - 1], 'end': times[i], 'frame': i - 1,
                           'params': {'seconds': dt}})

    step = [0.0] + [math.dist(positions[i], positions[i - 1]) for i in range(1, n)]
    for i in range(1, n):
        if times[i] - times[i - 1] > gap_limit:
            continue
        around = [step[k] for k in range(max(1, i - 10), min(n - 1, i + 10) + 1) if k != i]
        usual = median(around) if around else 0.0
        turn = 0.0
        if quaternions is not None:
            a, b = quaternions[i - 1], quaternions[i]
            dot = min(1.0, abs(sum(x * y for x, y in zip(a, b))))
            turn = 2 * math.acos(dot)
        if (step[i] > JUMP_MIN_M and step[i] > JUMP_FACTOR * usual + 0.5) or turn > TURN_JUMP_RAD:
            issues.append({'kind': 'jump', 'start': times[i - 1], 'end': times[i], 'frame': i,
                           'params': {'metres': step[i], 'degrees': math.degrees(turn)}})

    still = [False] * n
    worst = math.inf
    for i in range(STILL_WINDOW, n):
        span = times[i] - times[i - STILL_WINDOW]
        if span > 2 * STILL_WINDOW * spacing:
            continue
        expected = sum(speeds[i - STILL_WINDOW + 1:i + 1]) / STILL_WINDOW * span
        if expected < STILL_MIN_EXPECTED_M:
            continue
        moved = math.dist(positions[i], positions[i - STILL_WINDOW])
        if moved / expected < STILL_RATIO:
            for k in range(i - STILL_WINDOW, i + 1):
                still[k] = True
            worst = min(worst, moved / expected)
    i = 0
    while i < n:
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and still[j + 1]:
            j += 1
        if times[j] - times[i] >= WEAK_MIN_SECONDS:
            issues.append({'kind': 'weak_geometry', 'start': times[i], 'end': times[j],
                           'frame': (i + j) // 2, 'params': {'seconds': times[j] - times[i], 'ratio': worst}})
        i = j + 1
    return sorted(issues, key=lambda issue: issue['start'])


def describe(issue: dict[str, Any], t0: float) -> str:
    """Describe an issue in one line of plain words, times from the first output."""
    p = issue['params']
    return MESSAGES[issue['kind']].format(at=issue['start'] - t0, seconds=p.get('seconds', 0.0),
                                          metres=p.get('metres', 0.0), degrees=p.get('degrees', 0.0))
