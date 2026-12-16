// Checks the project file (docs/demo/project.js): a map, a trajectory, a second map and the page's
// state saved in one zip read back exactly (the points bit for bit, the poses to the nanometre, the
// state as written); a zip that is not a project (an Autoware map) is not taken for one; a newer
// project is refused.
//
//   node web/project_check.mjs
import assert from 'node:assert/strict';
import { PROJECT_VERSION, projectZip, readProject } from '../docs/demo/project.js';
import { autowareMapFiles, zipFiles } from '../docs/demo/map_export.js';

let seed = 3;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const map = Float32Array.from({ length: 3 * 50000 }, (_, k) => (k % 3 === 2 ? 5 : 200) * (random() - 0.5) + (k % 3 === 0 ? 12345.678 : 0));
const compare = Float32Array.from({ length: 3 * 2000 }, () => 50 * (random() - 0.5));
const n = 120;
const times = Float64Array.from({ length: n }, (_, i) => 1700000000.123456 + 0.1 * i);
const poses = new Float64Array(n * 7);
for (let i = 0; i < n; i++) {
  const a = 0.01 * i;
  poses.set([i * 0.5, Math.sin(a) * 3, 0.1 * i, 0, 0, Math.sin(a / 2), Math.cos(a / 2)], i * 7);
}
const state = {
  title: 'Parking lot ※ test',
  stats: { scans: '600 / 600', seconds: 59.9, distance: 177.9 },
  geo: { yaw: 0.3, tx: 12.5, ty: -4.25, origin: { latitude: 35.6812, longitude: 139.7671, altitude: 40 }, rms: 0.8, pairs: 55 },
  gcp: { name: 'site.csv', text: 'T1,100,200,30\nT2,150,260,31\n', north: true, apply: true,
    pairs: [{ name: 'T1', map: [1.5, 2.5, 0.25], check: false }, { name: 'T2', map: null, check: true }] },
  measure: [[0, 0, 0], [10, 0, 0.5], [10, 10, 1]],
};
const zip = projectZip({ map, trajectory: { times, poses }, compare, state });
const back = await readProject(zip);
assert.ok(back, 'read as a project');
assert.equal(back.state.format, 'lidarslam-project');
assert.equal(back.state.version, PROJECT_VERSION);
assert.deepEqual({ ...back.state, format: undefined, version: undefined }, { ...state, format: undefined, version: undefined });
assert.equal(back.map.length, map.length);
assert.ok(back.map.every((v, k) => v === map[k]), 'the map bit for bit');
assert.ok(back.compare.every((v, k) => v === compare[k]) && back.compare.length === compare.length, 'the second map bit for bit');
assert.equal(back.trajectory.times.length, n);
for (let i = 0; i < n; i++) {
  assert.ok(Math.abs(back.trajectory.times[i] - times[i]) < 1e-6, 'time');
  for (let j = 0; j < 7; j++) assert.ok(Math.abs(back.trajectory.poses[i * 7 + j] - poses[i * 7 + j]) < 1e-8, 'pose');
  for (let j = 0; j < 3; j++) assert.equal(back.trajectory.positions[i * 3 + j], back.trajectory.poses[i * 7 + j]);
}

// Without the optional parts.
const bare = await readProject(projectZip({ map, state: {} }));
assert.equal(bare.trajectory, null);
assert.equal(bare.compare, null);
// Not a project: an Autoware map zip, or not a zip.
assert.equal(await readProject(zipFiles(autowareMapFiles(map), 'lidarslam_autoware_map')), null);
assert.equal(await readProject(new Uint8Array(100)), null);
// A newer project is refused rather than half read.
await assert.rejects(readProject(projectZip({ map, state: { version: PROJECT_VERSION + 1 } })), /newer/);
console.log(`project OK: ${map.length / 3} points, ${n} poses, a second map and the state read back exactly (${(zip.length / 1e6).toFixed(2)} MB)`);
