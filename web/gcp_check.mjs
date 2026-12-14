// Checks the ground-control-point fit (docs/demo/gcp.js) and the saved files' precision in a
// projected frame (docs/demo/georef.js transformPoints, docs/demo/map_export.js): a map turned and
// moved into Japanese plane-rectangular coordinates (X north, hundreds of kilometres) is brought
// back from five picked marks (one a check point) to the millimetre; picking noise shows in the
// residuals; a wrongly picked mark stands out; the PCD, PLY and LAS of the map keep the millimetres.
//
//   node web/gcp_check.mjs
import { fitGcp, gcpCsv, parseGcpCsv } from '../docs/demo/gcp.js';
import { aboutLocalOrigin, placePoint, transformPoints, unplacePoint } from '../docs/demo/georef.js';
import { sitePlan } from '../docs/demo/site_plan.js';
import { classifyPoints } from '../docs/demo/classify.js';
import { encodeLas, encodePcd, encodePly } from '../docs/demo/map_export.js';
import { parsePcd, parsePly } from '../docs/demo/map_import.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };
const near = (a, b, tol) => Math.abs(a - b) <= tol;

// The truth: map frame -> survey (east, north, up): turned 37.5 degrees, moved far.
const truth = { yaw: (37.5 * Math.PI) / 180, tx: -23456.789, ty: -112345.678, tz: 41.25 };
const marks = [[0, 0, 0], [60, 5, 0.4], [55, 70, 1.2], [-10, 80, 0.8], [25, 35, 0.3]];
const names = ['T1', 'T2', 'T3', 'T4', 'C1'];
// The CSV a surveyor gives: name, X (north), Y (east), Z, with a header.
const csv = 'Point,X,Y,H\n' + marks.map((m, k) => {
  const [e, n, z] = placePoint(truth, ...m);
  return `${names[k]},${n.toFixed(3)},${e.toFixed(3)},${z.toFixed(3)}`;
}).join('\n') + '\n# a comment\nbad line\n';
const parsed = parseGcpCsv(csv, { northFirst: true });
check(parsed.points.length === 5 && parsed.skipped.length === 1 && parsed.skipped[0] === 8, `read 5 points, the bad line skipped (${JSON.stringify(parsed.skipped)})`);
check(near(parsed.points[1].e, placePoint(truth, ...marks[1])[0], 0.001), 'X north, Y east');
const flipped = parseGcpCsv('1 10 20 3\n2 11 21 4\n');
check(flipped.points[0].e === 10 && flipped.points[0].n === 20 && flipped.points[0].name === '1', 'space separated, X east by default');

// Exact picks: the transform back to the millimetre, the residuals zero.
const pairs = parsed.points.map((p, k) => ({ ...p, map: marks[k], check: p.name === 'C1' }));
const fit = fitGcp(pairs);
check(fit.valid && fit.controls === 4 && fit.checks === 1, 'four control points and a check point');
check(near(fit.yaw, truth.yaw, 2e-5) && near(fit.tx, truth.tx, 0.002) && near(fit.ty, truth.ty, 0.002) && near(fit.tz, truth.tz, 0.002),
  `the transform (${fit.yaw} ${fit.tx} ${fit.ty} ${fit.tz})`);
check(fit.control.horizontal < 0.002 && fit.check.horizontal < 0.002 && Math.abs(fit.scalePpm) < 50, 'exact picks: no residual, no scale');

// Picks off by a few centimetres (clicking points 5 cm apart): residuals of that size.
let seed = 7;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648) - 0.5;
const noisy = pairs.map((p) => ({ ...p, map: p.map.map((v) => v + 0.06 * random()) }));
const fn = fitGcp(noisy);
check(fn.control.horizontal > 0.003 && fn.control.horizontal < 0.05 && fn.check.horizontal < 0.08, `picking noise in the residuals (${fn.control.horizontal.toFixed(3)} m, check ${fn.check.horizontal.toFixed(3)} m)`);
// A mark picked 2 m off stands out.
const wrong = pairs.map((p, k) => (k === 2 ? { ...p, map: [p.map[0] + 2, p.map[1], p.map[2]] } : p));
const fw = fitGcp(wrong);
const worst = fw.residuals.filter((r) => !r.check).sort((a, b) => b.horizontal - a.horizontal)[0];
check(worst.name === 'T3' && worst.horizontal > 0.8, `a wrong pick stands out (${worst.name} ${worst.horizontal.toFixed(2)} m)`);
check(!fitGcp(pairs.slice(0, 1)).valid && fitGcp(pairs.slice(0, 1)).reason === 'few', 'one point is too few');
check(fitGcp([{ ...pairs[0] }, { ...pairs[1], map: [0.1, 0.1, 0] }]).reason === 'close', 'two points together are too close');

// The report: X north first as given, RMSE lines.
const report = gcpCsv(pairs, fit, { northFirst: true, title: 'test' });
const lines = report.split('\n');
check(lines[1].startsWith('name,role,survey X (north),survey Y (east)') && lines[2].startsWith('T1,control,') && lines[6].startsWith('C1,check,'), 'the report rows');
check(/RMSE control points \(4\),horizontal,0\.00\d,vertical/.test(report) && /RMSE check points \(1\)/.test(report), 'the report RMSE');

// The map in the survey frame: placed and back, and the files keep the millimetres.
const cloud = new Float32Array([0, 0, 0, 12.345, -6.789, 1.5, 60, 5, 0.4]);
const placed = transformPoints(cloud, fit);
const back = unplacePoint(fit, placed[3], placed[4], placed[5]);
check(placed instanceof Float64Array && near(back[0], 12.345, 1e-5) && near(back[2], 1.5, 1e-5), 'placed in 64-bit floats and back');
// The doubles after each header, read as written.
const body = (bytes, end) => {
  const at = new TextDecoder().decode(bytes.subarray(0, 400)).indexOf(end) + end.length;
  const dv = new DataView(bytes.buffer, bytes.byteOffset + at, placed.length * 8);
  return Array.from(placed, (_, i) => dv.getFloat64(8 * i, true));
};
const pcdBytes = encodePcd(placed), plyBytes = encodePly(placed);
check(new TextDecoder().decode(pcdBytes.subarray(0, 120)).includes('SIZE 8 8 8'), 'a far PCD in 64-bit floats');
check(new TextDecoder().decode(plyBytes.subarray(0, 200)).includes('property double x'), 'a far PLY in 64-bit floats');
check(new TextDecoder().decode(encodePcd(cloud).subarray(0, 120)).includes('SIZE 4 4 4'), 'a near PCD stays in 32-bit floats');
const err = (values) => Math.max(...values.map((v, i) => Math.abs(v - placed[i])));
check(err(body(pcdBytes, 'DATA binary\n')) === 0 && err(body(plyBytes, 'end_header\n')) === 0, 'PCD and PLY keep the coordinates exactly');
// The page's reader takes them back (as it keeps maps, in 32-bit floats about their own place).
check(parsePcd(pcdBytes).length === placed.length && parsePly(plyBytes).length === placed.length, 'the page reads them back');
const las = encodeLas(placed);
const dv = new DataView(las.buffer, las.byteOffset, las.byteLength);
const start = dv.getUint32(96, true);
const scale = [0, 1, 2].map((a) => dv.getFloat64(131 + 8 * a, true)), offset = [0, 1, 2].map((a) => dv.getFloat64(155 + 8 * a, true));
let lasErr = 0;
for (let p = 0; p < 3; p++) for (let a = 0; a < 3; a++) lasErr = Math.max(lasErr, Math.abs(dv.getInt32(start + 20 * p + 4 * a, true) * scale[a] + offset[a] - placed[3 * p + a]));
check(lasErr <= 0.0005, `the LAS keeps the millimetre (${lasErr})`);

// Far coordinates (UTM: a northing of 4000 km): the wall plan and the classes made about a local
// origin are those of the same site near zero, moved; made on the far points directly, the
// grids' cell numbers would collide.
const site = [];
for (let x = -30; x <= 30; x += 0.4) for (let y = -30; y <= 30; y += 0.4) site.push(x, y, 0);
for (const [x0, y0, x1, y1] of [[-10, -6, 10, -6], [10, -6, 10, 6], [10, 6, -10, 6], [-10, 6, -10, -6]]) {
  const n = Math.round(Math.hypot(x1 - x0, y1 - y0) / 0.08);
  for (let i = 0; i <= n; i++) for (let z = 0; z <= 5; z += 0.15) site.push(x0 + ((x1 - x0) * i) / n, y0 + ((y1 - y0) * i) / n, z);
}
const close = Float32Array.from(site);
const far = Float64Array.from(site, (v, i) => v + (i % 3 === 0 ? 523456.789 : i % 3 === 1 ? 4012345.678 : 0));
const local = aboutLocalOrigin(far);
check(local.ox === 523000 && local.oy === 4012000 && local.points instanceof Float32Array, `the local origin (${local.ox}, ${local.oy})`);
check(aboutLocalOrigin(close).points === close, 'points near zero are left as they are');
const planNear = sitePlan(close), planFar = sitePlan(local.points);
// Each wall near zero has its twin far off (moved back), ends in either order, within the plan's
// 0.2 m cells (their edges fall elsewhere about another origin). Made on the far points directly,
// the plan finds no wall at all.
const moveBack = (s) => [s.x0 + local.ox - 523456.789, s.y0 + local.oy - 4012345.678, s.x1 + local.ox - 523456.789, s.y1 + local.oy - 4012345.678];
const same = (a, b) => (near(a[0], b[0], 0.25) && near(a[1], b[1], 0.25) && near(a[2], b[2], 0.25) && near(a[3], b[3], 0.25)) ||
  (near(a[0], b[2], 0.25) && near(a[1], b[3], 0.25) && near(a[2], b[0], 0.25) && near(a[3], b[1], 0.25));
const wallsMatch = planNear.segments.length === 4 && planFar.segments.length === 4 &&
  planNear.segments.every((s) => planFar.segments.some((f) => same([s.x0, s.y0, s.x1, s.y1], moveBack(f))));
check(wallsMatch, `the wall plan far off equals the one near zero (${planNear.segments.length} / ${planFar.segments.length} walls)`);
const classesNear = classifyPoints(close).classes, classesFar = classifyPoints(local.points).classes;
let differ = 0;
for (let p = 0; p < classesNear.length; p++) if (classesNear[p] !== classesFar[p]) differ++;
check(differ / classesNear.length < 0.002, `the classes far off equal those near zero (${differ} of ${classesNear.length} differ)`);

if (failures.length) {
  console.error('gcp_check: FAILED\n  ' + failures.join('\n  '));
  process.exit(1);
}
console.log(`gcp_check: ok (turn ${(fit.yaw * 180 / Math.PI).toFixed(4)}°, noisy picks ${(100 * fn.control.horizontal).toFixed(1)} cm, check ${(100 * fn.check.horizontal).toFixed(1)} cm; wrong pick ${worst.horizontal.toFixed(2)} m)`);
