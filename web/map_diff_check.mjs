// Checks the page's map comparison (docs/demo/map_diff.js) on a synthetic site: ground, an
// L-shaped building, a wall, poles and three cars. The second visit has one car gone and a new
// container, was mapped in its own frame (turned 100 degrees and moved) and covers only part of the
// site. The alignment recovers the frame; the gone car is "removed" and the container "added", and
// little else; the part the second visit did not reach is "not seen", not "removed".
//
//   node web/map_diff_check.mjs
import { IDENTITY, PointIndex, alignMaps, apply, changeObjects, compareMaps, objectsCsv, compose, diffCsv, diffPly, downsample, mergeMaps, transformCloud } from '../docs/demo/map_diff.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

let seed = 7;
const rand = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const box = (out, x0, y0, z0, x1, y1, z1, step = 0.1) => {  // the surface of a box
  for (let x = x0; x <= x1 + 1e-9; x += step) for (let y = y0; y <= y1 + 1e-9; y += step) out.push(x, y, z1);
  for (let x = x0; x <= x1 + 1e-9; x += step) for (let z = z0; z <= z1 + 1e-9; z += step) out.push(x, y0, z, x, y1, z);
  for (let y = y0; y <= y1 + 1e-9; y += step) for (let z = z0; z <= z1 + 1e-9; z += step) out.push(x0, y, z, x1, y, z);
};
const site = ({ gone = false, container = false } = {}) => {
  const pts = [];
  for (let x = -30; x <= 50; x += 0.2) for (let y = -20; y <= 20; y += 0.2) pts.push(x, y, 0);
  box(pts, -25, 8, 0, 5, 18, 9, 0.2);     // the building's long wing
  box(pts, -25, -15, 0, -15, 8, 9, 0.2);  // its short wing
  box(pts, 20, 12, 0, 45, 12.3, 3, 0.15); // a wall
  for (const [x, y] of [[0, -8], [12, -8], [24, -8], [36, -8], [30, 4]]) box(pts, x, y, 0, x + 0.3, y + 0.3, 5, 0.1);
  box(pts, 2, 0, 0, 6.5, 1.8, 1.5);       // car 1
  if (!gone) box(pts, 10, 0, 0, 14.5, 1.8, 1.5);  // car 2: gone on the second visit
  box(pts, 32, -4, 0, 36.5, -2.2, 1.6);   // car 3
  if (container) box(pts, -5, -12, 0, 1, -9.5, 2.6);
  return pts;
};
const first = Float32Array.from(site());
// The second visit: its own frame, a little noise, and only x < 25 of the site.
const truth = { R: [Math.cos(1.75), -Math.sin(1.75), 0, Math.sin(1.75), Math.cos(1.75), 0, 0, 0, 1], t: [6, -40, 0.3] };
const raw = site({ gone: true, container: true }).filter((_, k, a) => true);
const second = [];
for (let p = 0; p < raw.length; p += 3) {
  if (raw[p] > 25) continue;
  const [x, y, z] = apply(truth, raw[p] + 0.01 * (rand() - 0.5), raw[p + 1] + 0.01 * (rand() - 0.5), raw[p + 2] + 0.01 * (rand() - 0.5));
  second.push(x, y, z);
}
const secondCloud = Float32Array.from(second);

// The index and the helpers.
const idx = new PointIndex(Float32Array.from([0, 0, 0, 1, 0, 0, 0.05, 0.02, 0]), 0.5);
check(idx.nearest(0.04, 0.02, 0).index === 2 && idx.nearest(5, 5, 5).index === -1, 'nearest neighbours within the cell');
check(downsample(first, 1).length < first.length / 10, 'downsampling keeps one point per cube');

const t0 = Date.now();
const align = alignMaps(first, secondCloud);
const alignMs = Date.now() - t0;
// The transform found takes the second frame back: composed with the truth it is the identity.
const back = (x, y, z) => apply(align.T, ...apply(truth, x, y, z));
let worst = 0;
for (const p of [[0, 0, 0], [20, 10, 5], [-20, -10, 2]]) worst = Math.max(worst, Math.hypot(...back(...p).map((v, k) => v - p[k])));
check(worst < 0.05, `the second map lands on the first (within ${worst.toFixed(3)} m)`);
check(align.inliers > 0.9, `alignment inliers ${(100 * align.inliers).toFixed(1)} %`);

const r = compareMaps(first, secondCloud);
check(r.rms < 0.06, `the kept points are close (rms ${r.rms.toFixed(3)} m)`);
const at = (cloud, flags, v, test) => {
  let n = 0;
  for (let p = 0; p < flags.length; p++) if (flags[p] === v && test(cloud[3 * p], cloud[3 * p + 1], cloud[3 * p + 2])) n++;
  return n;
};
const inCar2 = (x, y, z) => x >= 9.9 && x <= 14.6 && y >= -0.1 && y <= 1.9 && z > 0.25;  // above the ground's reach
const inContainer = (x, y, z) => x >= -5.1 && x <= 1.1 && y >= -12.1 && y <= -9.4 && z > 0.25;
const car2 = at(first, r.removed, 1, inCar2), car2All = at(first, r.removed, 0, inCar2) + car2;
check(car2 > 0.95 * car2All, `the gone car is removed (${car2} of ${car2All} points)`);
const removedElsewhere = r.counts.removed - car2;
check(removedElsewhere < 0.002 * r.counts.kept, `little else is removed (${removedElsewhere} points)`);
const cont = at(r.aligned, r.added, 1, inContainer), contAll = at(r.aligned, r.added, 0, inContainer) + cont;
check(cont > 0.9 * contAll, `the container is added (${cont} of ${contAll} points)`);
const addedElsewhere = r.counts.added - cont;
check(addedElsewhere < 0.002 * r.counts.keptSecond, `little else is added (${addedElsewhere} points)`);
const farUnseen = at(first, r.removed, 2, (x) => x > 30), far = at(first, r.removed, 0, (x) => x > 30) + at(first, r.removed, 1, (x) => x > 30) + farUnseen;
check(farUnseen === far, `the part the second visit did not reach is not seen, not removed (${farUnseen} of ${far})`);
check(at(first, r.removed, 1, (x) => x > 30) === 0, 'nothing is removed where the second visit did not go');

// Already aligned: the transform given is used as it is.
const given = compareMaps(first, transformCloud(IDENTITY, first), { transform: IDENTITY });
check(given.counts.removed === 0 && given.counts.added === 0, 'a map against itself has no changes');

// Merged: all of the first map and what only the second has (the container, the part it alone
// covers is none here), the shared places not doubled.
const merged = mergeMaps(first, secondCloud, r.T);
check(merged.points.length === first.length + 3 * merged.fromSecond, 'the merged map is the first plus what the second adds');
check(merged.fromSecond >= cont && merged.fromSecond <= r.counts.added + r.counts.unseenSecond, `only what the second map adds is merged (${merged.fromSecond} of ${secondCloud.length / 3} points)`);
const mergedTail = merged.points.subarray(first.length);
let inBox = 0;
for (let p = 0; p < mergedTail.length; p += 3) if (inContainer(mergedTail[p], mergedTail[p + 1], mergedTail[p + 2])) inBox++;
check(inBox >= 0.9 * contAll, `the container is in the merged map (${inBox} points)`);
check(mergeMaps(first, first, IDENTITY).fromSecond === 0, 'a map merged with itself adds nothing');
// Georeferenced: the transform led on into the saved frame takes a second-map point to where its
// first-map counterpart is saved.
const P = { R: [Math.cos(0.4), -Math.sin(0.4), 0, Math.sin(0.4), Math.cos(0.4), 0, 0, 0, 1], t: [300, 200, 0] };
const savedCsv = diffCsv({ ...r, T: compose(P, r.T) }, { frame: 'saved (georeferenced)' });
const val = (name) => Number(savedCsv.split('\n').find((l) => l.startsWith(name + ',')).split(',')[1]);
const Rs = [11, 12, 13, 21, 22, 23, 31, 32, 33].map((k) => val(`rotation r${k}`)), ts = ['x', 'y', 'z'].map((k) => val(`translation ${k}`));
const probe = [20, 10, 5], landed = apply({ R: Rs, t: ts }, ...apply(truth, ...probe)), want = apply(P, ...probe);
check(savedCsv.includes('frame,saved (georeferenced),') && Math.hypot(...landed.map((v, k) => v - want[k])) < 0.06, 'the CSV transform leads into the saved frame');
// The changes as objects: one removed (the car, 4.5 x 1.8 x 1.5 m) and one added (the container,
// 6 x 2.5 x 2.6 m), nothing else of size.
const gone = changeObjects(first, r.removed), came = changeObjects(r.aligned, r.added);
const near2 = (a, b, tol) => a.every((v, k) => Math.abs(v - b[k]) <= tol);
check(gone.length === 1 && near2(gone[0].size, [4.5, 1.8, 1.25], 0.35) && near2(gone[0].centre.slice(0, 2), [12.25, 0.9], 0.3),
  `the gone car is one removed object (${gone.map((o) => o.size.map((v) => v.toFixed(2)).join(' x ')).join('; ')})`);
check(came.length === 1 && near2(came[0].size, [6, 2.5, 2.35], 0.35) && near2(came[0].centre.slice(0, 2), [-2, -10.75], 0.3),
  `the container is one added object (${came.map((o) => o.size.map((v) => v.toFixed(2)).join(' x ')).join('; ')})`);
check(Math.abs(gone[0].footprint - 4.5 * 1.8) < 0.3 * 4.5 * 1.8, `the car's footprint (${gone[0].footprint.toFixed(1)} m²)`);
const lone = new Float32Array([0, 0, 0, 5, 5, 5]);
check(changeObjects(lone, new Uint8Array([1, 1])).length === 0, 'stray changed points are no object');
const ocsv = objectsCsv(gone, came, { T: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [100, 0, 0] }, frame: 'saved (georeferenced)' }).split('\n');
const cell = (row, k) => Number(ocsv[row].split(',')[k]);
check(ocsv[0].startsWith('change,id,centre x') && ocsv[1].startsWith('removed,1,') && Math.abs(cell(1, 2) - (gone[0].centre[0] + 100)) < 1e-3 &&
  ocsv[2].startsWith('added,1,') && Math.abs(cell(2, 2) - (came[0].centre[0] + 100)) < 1e-3 && ocsv[1].endsWith(',saved (georeferenced)'), 'the objects CSV, moved into the saved frame');
// The files.
const ply = diffPly(first, r.aligned, r.removed, r.added);
const head = new TextDecoder().decode(ply.subarray(0, 400));
const vertices = Number(/element vertex (\d+)/.exec(head)[1]);
check(vertices === first.length / 3 + r.counts.added, 'the PLY has the first map and the added points');
check(ply.length === head.indexOf('end_header\n') + 11 + vertices * 15, 'the PLY is 15 bytes a point');
const csv = diffCsv(r, { title: 'test' }).split('\n');
check(csv[0] === 'item,value,unit' && csv.some((l) => l.startsWith(`removed points (first map only),${r.counts.removed}`)) && csv.some((l) => l.startsWith('translation z,')), 'the CSV has the counts and the transform');

if (failures.length) {
  console.error(`map_diff_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`map_diff_check: ok (aligned in ${alignMs} ms to ${worst.toFixed(3)} m, ${r.counts.removed} removed, ${r.counts.added} added, ${r.counts.unseenFirst} not seen)`);
