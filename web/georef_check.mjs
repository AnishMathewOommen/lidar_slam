// Checks the page's GNSS placement and lanelet2 map (docs/demo/georef.js) on the synthetic GNSS
// bag of web/make_test_bag.py --gnss-reference: its NavSatFix messages (read with the page's
// reader) are the reference trajectory turned by 30 degrees and placed at Tokyo Station, so fitting
// the reference trajectory to them must find that yaw and origin. Writes into OUT_DIR the Autoware
// map zip with map_projector_info.yaml and lanelet2_map.osm, and the values to compare
// (georef.json), for web/georef_verify.py.
//
//   node web/georef_check.mjs BAG_DIR REFERENCE.tum OUT_DIR
import { readFileSync, readdirSync, writeFileSync, openSync, readSync, fstatSync } from 'node:fs';
import { createRequire } from 'node:module';
import { join } from 'node:path';
import { alignToGnss, lanelet2Osm, projectorInfoYaml, transformPoints } from '../docs/demo/georef.js';
import { autowareMapFiles, zipFiles } from '../docs/demo/map_export.js';

const require = createRequire(import.meta.url);
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');
const BagDoctor = require('../docs/demo/bag_doctor.js');

const [bagDir, referencePath, out] = process.argv.slice(2);
if (!out) { console.error('usage: node web/georef_check.mjs BAG_DIR REFERENCE.tum OUT_DIR'); process.exit(2); }
const name = readdirSync(bagDir).find((f) => f.endsWith('.db3') || f.endsWith('.mcap'));
const fd = openSync(join(bagDir, name), 'r');
const source = {
  size: fstatSync(fd).size,
  readAt(offset, length) { const b = Buffer.alloc(length); readSync(fd, b, 0, length, offset); return new Uint8Array(b.buffer, b.byteOffset, length); },
};
const reader = Rosbag2.openStorage(source, name);
const doctor = BagDoctor.diagnose(reader, Rosbag2);
if (!doctor.gnss) throw new Error('the doctor found no GNSS topic');
const fixes = [];
for (const m of reader.messages([doctor.gnss.id])) {
  const f = Rosbag2.decodeNavSatFix(m.data, m.encoding);
  fixes.push({ t: f.sec + f.nsec * 1e-9, status: f.status, latitude: f.latitude, longitude: f.longitude, altitude: f.altitude });
}

const rows = readFileSync(referencePath, 'utf8').split('\n').filter((l) => l.trim() && !l.startsWith('#')).map((l) => l.split(/\s+/).map(Number));
const times = new Float64Array(rows.map((r) => r[0]));
const xyz = new Float64Array(rows.flatMap((r) => [r[1], r[2], r[3]]));
const align = alignToGnss(fixes, times, xyz, rows.length);
const yawDeg = align.yaw * 180 / Math.PI;
const failures = [];
if (!align.valid) failures.push(`alignment not valid (${align.reason})`);
if (Math.abs(yawDeg - 30) > 0.01) failures.push(`yaw ${yawDeg} deg, expected 30`);
if (align.rms > 0.01) failures.push(`rms ${align.rms} m`);
if (align.pairs < fixes.length - 2) failures.push(`${align.pairs} pairs of ${fixes.length} fixes`);
if (Math.abs(align.origin.latitude - 35.681236) > 1e-9 || Math.abs(align.origin.longitude - 139.767125) > 1e-9) {
  failures.push(`origin ${align.origin.latitude}, ${align.origin.longitude}`);
}
// The first pose lands on the origin.
const first = transformPoints(new Float32Array([xyz[0], xyz[1], xyz[2]]), align);
if (Math.hypot(first[0], first[1]) > 0.01) failures.push(`first pose at ${first[0]}, ${first[1]} m from the origin`);

// A map of points along the trajectory, and its Autoware files with the GNSS origin.
const used = Math.min(rows.length, 100);
const path = [];
const points = [];
for (let i = 0; i < rows.length; i++) path.push([xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]]);
for (let i = 0; i < used; i++) {
  for (let k = 0; k < 20; k++) points.push(xyz[i * 3] + (k - 10) * 0.3, xyz[i * 3 + 1] + (k % 5) * 0.4, xyz[i * 3 + 2]);
}
const enuPath = path.map((p) => [...transformPoints(new Float32Array(p), align)]);
const lanelet = lanelet2Osm(enuPath, align.origin);
const files = autowareMapFiles(transformPoints(new Float32Array(points), align), 20.0,
  { projectorInfo: projectorInfoYaml(align.origin), lanelet2: lanelet.xml });
writeFileSync(join(out, 'autoware_map_gnss.zip'), zipFiles(files, 'lidarslam_autoware_map'));
writeFileSync(join(out, 'lanelet2_map.osm'), lanelet.xml);
writeFileSync(join(out, 'georef.json'), JSON.stringify({
  latitude: String(align.origin.latitude), longitude: String(align.origin.longitude), yaw_deg: yawDeg,
  rms: align.rms, pairs: align.pairs, lanelets: lanelet.lanelets, path_length: enuPath.length,
}, null, 1));
// Without GNSS: a local projector, and the lanelet2 nodes about 0, 0.
if (projectorInfoYaml(null) !== 'projector_type: Local\n') failures.push('local projector text');
if (lanelet.lanelets < 2) failures.push(`${lanelet.lanelets} lanelet(s) along the path`);
if (failures.length) { console.error(failures.join('\n')); process.exit(1); }
console.log(`georef OK: yaw ${yawDeg.toFixed(4)} deg, rms ${(align.rms * 1000).toFixed(2)} mm, ${align.pairs} fixes, ${lanelet.lanelets} lanelets`);

// The lane editor's options: width, speed limit, lanelet length and trimming.
{
  const straight = [];
  for (let i = 0; i <= 100; i++) straight.push([i, 0, 0]);
  const lane = lanelet2Osm(straight, null, { laneWidth: 4.2, speedLimit: 30, segmentLength: 20, from: 0.1, to: 0.6 });
  const problems = [];
  const span = Math.hypot(lane.left[0][0] - lane.right[0][0], lane.left[0][1] - lane.right[0][1]);
  if (Math.abs(span - 4.2) > 1e-9) problems.push(`lane width ${span}`);
  if (Math.abs(lane.left[0][0] - 10) > 1e-9 || Math.abs(lane.left[lane.left.length - 1][0] - 60) > 1e-9) {
    problems.push(`trimmed lane from ${lane.left[0][0]} to ${lane.left[lane.left.length - 1][0]}, expected 10 to 60`);
  }
  if (lane.lanelets !== 2) problems.push(`${lane.lanelets} lanelets for 50 m at 20 points, expected 2`);
  if (!lane.xml.includes('<tag k="speed_limit" v="30" />')) problems.push('speed limit tag');
  if (problems.length) {
    console.error(problems.join('\n'));
    process.exit(1);
  }
  console.log('lane options OK: 4.2 m wide, 30 km/h, trimmed to 10-60 m, 2 lanelets');
}
