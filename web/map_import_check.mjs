// Checks the page's map opening (docs/demo/map_import.js) on the files of web/make_map_files.py
// (PCD ascii / binary / binary_compressed, PLY ascii / binary LE / BE, LAS 1.2 / 1.4, TUM, an
// Autoware map zip) and on the page's own exports (docs/demo/map_export.js: PCD, PLY, LAS, the
// Autoware zip): every format must give back the reference points (exactly; LAS within its 1 mm
// quantum), the trajectory, the LocalCartesian origin and the lanelet2 map, and an Autoware zip
// must not count map.pcd on top of its tiles.
//
//   node web/map_import_check.mjs FILES_DIR
import { readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import { openMapFiles } from '../docs/demo/map_import.js';
import { autowareMapFiles, encodeLas, encodePcd, encodePly, zipFiles } from '../docs/demo/map_export.js';
import { projectorInfoYaml } from '../docs/demo/georef.js';

const dir = process.argv[2];
if (!dir) {
  console.error('usage: node web/map_import_check.mjs FILES_DIR');
  process.exit(2);
}
const raw = readFileSync(join(dir, 'points.f32'));
const ref = new Float32Array(raw.buffer, raw.byteOffset, raw.length / 4);
const failures = [];
// The opened points against the reference, as sets sorted by x, y, z (tiles reorder them).
function sameCloud(name, got, tolerance) {
  const sorted = (p) => {
    const rows = [];
    for (let i = 0; i < p.length; i += 3) rows.push([p[i], p[i + 1], p[i + 2]]);
    return rows.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
  };
  if (got.length !== ref.length) return failures.push(`${name}: ${got.length / 3} points, expected ${ref.length / 3}`);
  const a = sorted(got);
  const b = sorted(ref);
  let worst = 0;
  for (let i = 0; i < a.length; i++) for (let k = 0; k < 3; k++) worst = Math.max(worst, Math.abs(a[i][k] - b[i][k]));
  if (worst > tolerance) failures.push(`${name}: points differ by ${worst}`);
  return worst;
}
const file = (name) => ({ name, bytes: new Uint8Array(readFileSync(join(dir, name))) });

for (const name of readdirSync(dir).filter((f) => /^map_.*\.(pcd|ply|las)$/.test(f)).sort()) {
  const opened = await openMapFiles([file(name)]);
  const worst = sameCloud(name, opened.points, name.endsWith('.las') ? 0.0005 + 1e-4 : 0);
  console.log(`${name}: ${opened.points.length / 3} points${typeof worst === 'number' ? `, max difference ${worst}` : ''}`);
}

const withTum = await openMapFiles([file('map_binary.pcd'), file('trajectory.tum')]);
if (!withTum.trajectory || withTum.trajectory.times.length !== 20 || withTum.trajectory.positions[3 * 19 + 1] !== 19) {
  failures.push('trajectory.tum not read');
}

const autoware = await openMapFiles([file('autoware_map.zip')]);
sameCloud('autoware_map.zip', autoware.points, 0);
if (!autoware.origin || autoware.origin.latitude !== 35.681236 || autoware.origin.longitude !== 139.767125) failures.push('origin not read');
if (!autoware.lanelet2 || !autoware.lanelet2.includes('<osm')) failures.push('lanelet2 not read');
if (!autoware.skipped.some((s) => /map\.pcd$/.test(s.name))) failures.push('map.pcd was not skipped beside the tiles');
console.log(`autoware_map.zip: ${autoware.points.length / 3} points from ${autoware.sources.length} tiles, origin ${autoware.origin && autoware.origin.latitude}`);

// The page's own exports open again.
const exports = [['export.pcd', encodePcd(ref), 0], ['export.ply', encodePly(ref), 0], ['export.las', encodeLas(ref), 0.0005 + 1e-4]];
for (const [name, bytes, tol] of exports) sameCloud(name, (await openMapFiles([{ name, bytes }])).points, tol);
const zip = zipFiles(autowareMapFiles(ref, 20.0, { projectorInfo: projectorInfoYaml({ latitude: 35.5, longitude: 139.5 }) }), 'lidarslam_autoware_map');
const reopened = await openMapFiles([{ name: 'lidarslam_autoware_map.zip', bytes: zip }]);
sameCloud('page Autoware zip', reopened.points, 0);
if (!reopened.origin || reopened.origin.latitude !== 35.5) failures.push('page Autoware zip origin');
console.log(`page exports reopen: PCD, PLY, LAS, Autoware zip (${reopened.sources.length} tiles)`);

if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log('map import OK');
