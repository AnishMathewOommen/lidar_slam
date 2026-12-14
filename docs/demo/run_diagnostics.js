// The run report: what may have gone wrong while mapping, found from the odometry's outputs, in
// time order, each with where it happened (the output frame index) so the page can mark and show
// it. From RKO-LIO's own diagnostics (web/slam_web.cpp slam_output_diagnostics, slam_warning_*):
//
//   gap               the data stops for a while (no scans for > max(0.5 s, 5 x the usual spacing))
//   jump              the position or heading leaps between two scans, far beyond the motion
//                     around it (a registration failure)
//   weak_geometry     for >= 0.5 s the scans could not tell how far the sensor moved: the odometry
//                     estimates a speed (from the IMU and its motion model) but its position moves
//                     less than 0.3 of that over 0.5 s windows (a long corridor, tunnel, open
//                     field: RKO-LIO's point-to-point ICP then holds the position still, and the
//                     map is shortened there)
//   dropped           the odometry dropped scans (its warnings)
//
// Healthy recordings stay far from the thresholds: on the MID-360 demo clips (60 s and the 4-min
// loop) the moved / expected distance is >= 0.48 (0.97 at the 1st percentile), steps are <= 7.6 m/s
// and turns <= 0.41 rad/s, and the report is empty; in web/make_test_bag.py's corridor it is
// 0.05-0.3 (web/run_diagnostics_check.js).
//
//   RunDiagnostics.analyze({ times, positions, quaternions, diagnostics, warnings }) -> issues
//     times: Float64Array n (s); positions: n x 3; quaternions: n x 4 (x y z w);
//     diagnostics: n x 2 (the odometry's speed and turn rate estimates); warnings: [{ time, text }]
//   issue: { kind, start, end (s), frame (index to show), params }
/* exported RunDiagnostics */
'use strict';

const RunDiagnostics = (() => {
  const STILL_RATIO = 0.3;  // moved / expected distance
  const STILL_WINDOW = 5;  // frames (0.5 s at 10 Hz)
  const STILL_MIN_EXPECTED_METRES = 0.5;
  const WEAK_MIN_SECONDS = 0.5;
  const GAP_MIN_SECONDS = 0.5;
  const JUMP_MIN_METRES = 1.0;
  const JUMP_FACTOR = 4;
  const TURN_JUMP_RAD = 0.5;  // in one step (healthy: < 0.05)

  const median = (values) => {
    const s = values.filter(Number.isFinite).sort((a, b) => a - b);
    return s.length ? s[s.length >> 1] : 0;
  };

  function analyze({ times, positions, quaternions, diagnostics, warnings = [] }) {
    const n = times.length;
    const issues = [];
    if (n < 2) return issues;
    const steps = [];
    for (let i = 1; i < n; i++) steps.push(times[i] - times[i - 1]);
    const spacing = median(steps);

    // Gaps.
    for (let i = 1; i < n; i++) {
      const dt = times[i] - times[i - 1];
      if (dt > Math.max(GAP_MIN_SECONDS, 5 * spacing)) {
        issues.push({ kind: 'gap', start: times[i - 1], end: times[i], frame: i - 1, params: { seconds: dt } });
      }
    }

    // Jumps: a step much longer than the steps around it, or a sudden turn.
    const dist = (i) => Math.hypot(positions[i * 3] - positions[i * 3 - 3], positions[i * 3 + 1] - positions[i * 3 - 2],
      positions[i * 3 + 2] - positions[i * 3 - 1]);
    const stepLen = [0];
    for (let i = 1; i < n; i++) stepLen.push(dist(i));
    for (let i = 1; i < n; i++) {
      const dt = times[i] - times[i - 1];
      if (dt > Math.max(GAP_MIN_SECONDS, 5 * spacing)) continue;  // reported as a gap
      const around = [];
      for (let k = Math.max(1, i - 10); k <= Math.min(n - 1, i + 10); k++) if (k !== i) around.push(stepLen[k]);
      const usual = median(around);
      let turn = 0;
      if (quaternions) {
        const a = quaternions.subarray(i * 4 - 4, i * 4);
        const b = quaternions.subarray(i * 4, i * 4 + 4);
        const dot = Math.min(1, Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]));
        turn = 2 * Math.acos(dot);
      }
      if ((stepLen[i] > JUMP_MIN_METRES && stepLen[i] > JUMP_FACTOR * usual + 0.5) || turn > TURN_JUMP_RAD) {
        issues.push({ kind: 'jump', start: times[i - 1], end: times[i], frame: i, params: { metres: stepLen[i], degrees: turn * 180 / Math.PI } });
      }
    }

    // Weak geometry: windows where the position moved much less than the estimated speed says.
    const still = new Uint8Array(n);
    let worst = Infinity;
    for (let i = STILL_WINDOW; i < n; i++) {
      const span = times[i] - times[i - STILL_WINDOW];
      if (span > 2 * STILL_WINDOW * spacing) continue;  // across a gap
      let speed = 0;
      for (let k = i - STILL_WINDOW + 1; k <= i; k++) speed += diagnostics[k * 2];
      const expected = speed / STILL_WINDOW * span;
      if (expected < STILL_MIN_EXPECTED_METRES) continue;
      const moved = Math.hypot(positions[i * 3] - positions[(i - STILL_WINDOW) * 3],
        positions[i * 3 + 1] - positions[(i - STILL_WINDOW) * 3 + 1], positions[i * 3 + 2] - positions[(i - STILL_WINDOW) * 3 + 2]);
      if (moved / expected < STILL_RATIO) {
        for (let k = i - STILL_WINDOW; k <= i; k++) still[k] = 1;
        worst = Math.min(worst, moved / expected);
      }
    }
    for (let i = 0; i < n;) {
      if (!still[i]) { i++; continue; }
      let j = i;
      while (j + 1 < n && still[j + 1]) j++;
      if (times[j] - times[i] >= WEAK_MIN_SECONDS) {
        issues.push({ kind: 'weak_geometry', start: times[i], end: times[j], frame: Math.round((i + j) / 2),
          params: { seconds: times[j] - times[i], ratio: worst } });
      }
      i = j + 1;
    }

    // The odometry's own warnings (dropped scans), grouped.
    const dropped = warnings.filter((w) => /dropping/i.test(w.text));
    if (dropped.length) {
      const first = dropped[0].time;
      const frame = Math.max(0, times.findIndex((t) => t >= first));
      issues.push({ kind: 'dropped', start: first, end: dropped[dropped.length - 1].time, frame,
        params: { count: dropped.length, text: dropped[0].text } });
    }
    return issues.sort((a, b) => a.start - b.start);
  }

  return { analyze };
})();

if (typeof module !== 'undefined') module.exports = RunDiagnostics;
