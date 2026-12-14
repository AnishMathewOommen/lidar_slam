// Checks the page's terrain model and contours (docs/demo/terrain.js) on a synthetic site: sloping
// ground with a 3 m hill, a 10 m x 10 m building with an 8 m roof and a tree. The DTM follows the
// true ground (under the building too, filled from around it) and leaves the building and the tree
// out; every contour lies on its height of the true ground; the hill's top contours are closed
// loops; the ASCII grid, DXF and SVG carry the grid and the contours; moved by a georeference, the
// grid holds the same heights.
//
//   node web/terrain_check.mjs
import { contourInterval, contours, contoursDxf, contoursSvg, hillshade, terrainAsc, terrainGrid } from '../docs/demo/terrain.js';
import { SITE_PLAN_DEFAULTS, groundModel } from '../docs/demo/site_plan.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

const truth = (x, y) => 0.05 * x + 0.02 * y + 3 * Math.exp(-((x - 15) ** 2 + (y - 10) ** 2) / 60);
const inBuilding = (x, y) => x >= -15 && x <= -5 && y >= -5 && y <= 5;
const points = [];
for (let x = -30; x <= 30; x += 0.2) for (let y = -20; y <= 20; y += 0.2) {
  if (inBuilding(x, y)) points.push(x, y, truth(-15, 0) + 8);  // the roof hides the ground
  else points.push(x, y, truth(x, y));
}
for (let x = -15; x <= -5; x += 0.1) for (let z = 0; z <= 8; z += 0.1) {
  points.push(x, -5, truth(x, -5) + z, x, 5, truth(x, 5) + z);
}
for (let k = 0; k < 4000; k++) {  // a tree crown 3-7 m up at (5, -10)
  const a = k * 2.399, r = 2 * Math.sqrt((k % 97) / 97);
  points.push(5 + r * Math.cos(a), -10 + r * Math.sin(a), truth(5, -10) + 3 + 4 * ((k * 0.618) % 1));
}
const cloud = Float32Array.from(points);
const count = cloud.length / 3;
const ground = groundModel(cloud, count, SITE_PLAN_DEFAULTS);
const grid = terrainGrid(cloud, count, ground);
check(grid && grid.cell === 0.5, 'a 0.5 m grid');

// The DTM against the truth, at every known square.
let sq = 0, n = 0, worst = 0, unknown = 0;
for (let j = 0; j < grid.height; j++) for (let i = 0; i < grid.width; i++) {
  const v = grid.z[j * grid.width + i];
  const x = grid.minX + (i + 0.5) * grid.cell, y = grid.minY + (j + 0.5) * grid.cell;
  if (Number.isNaN(v)) { unknown++; continue; }
  const e = v - truth(x, y);
  sq += e * e; n++;
  if (!inBuilding(x, y)) worst = Math.max(worst, Math.abs(e));
}
const rms = Math.sqrt(sq / n);
check(rms < 0.1, `the DTM follows the ground (RMS ${rms.toFixed(3)} m)`);
check(worst < 0.35, `outside the building the DTM is within 0.35 m everywhere (worst ${worst.toFixed(2)} m)`);
check(unknown === 0, `every square is known, under the building too (${unknown} unknown)`);

// Contours lie on their height of the true ground; the hill's top makes closed loops.
const interval = contourInterval(grid);
check(interval === 0.2, `a 0.2 m interval for ~6.7 m of relief, at most 30 lines (${interval})`);
const spiked = { ...grid, z: grid.z.slice() };
for (let k = 0; k < 20; k++) spiked.z[k * 37] = 50;
check(contourInterval(spiked) === interval, 'a few odd squares (20 at 50 m) leave the interval as it is');
const lines = contours(grid, 0.5);
let off = 0, total = 0;
for (const l of lines) for (let k = 0; k < l.points.length; k += 2) {
  const x = l.points[k], y = l.points[k + 1];
  if (inBuilding(x, y) || Math.hypot(x - 5, y + 10) < 3) continue;
  total++;
  if (Math.abs(truth(x, y) - l.level) > 0.15) off++;
}
check(total > 1000 && off / total < 0.01, `contours lie on their height (${off} of ${total} vertices off by more than 0.15 m)`);
const top = lines.filter((l) => l.level > truth(15, 10) - 1.1);
const closed = top.filter((l) => l.points.length >= 8 && l.points[0] === l.points[l.points.length - 2] && l.points[1] === l.points[l.points.length - 1]);
check(top.length > 0 && closed.length === top.length, `the hill's top contours are closed loops (${closed.length} of ${top.length})`);
const levels = new Set(lines.map((l) => l.level));
check([...levels].every((v) => Math.abs(v / 0.5 - Math.round(v / 0.5)) < 1e-9), 'every level is a multiple of the interval');
check(lines.some((l) => l.index) && lines.every((l) => l.index === (Math.round(l.level / 0.5) % 5 === 0)), 'every 5th level is an index contour');

// The files.
const asc = terrainAsc(grid).split('\n');
check(asc[0] === `ncols ${grid.width}` && asc[1] === `nrows ${grid.height}` && asc.length === 6 + grid.height + 1, 'the ASCII grid has its header and a row per grid row');
check(asc[6].split(' ').length === grid.width, 'a row per grid row, a value per square');
const firstRow = asc[6].split(' ').map(Number);  // the top row (maxY)
check(Math.abs(firstRow[3] - grid.z[(grid.height - 1) * grid.width + 3]) < 1e-3, 'the ASCII grid starts at the top row');
const dxf = contoursDxf(lines).split('\n');
check(dxf.filter((l) => l === 'POLYLINE').length === lines.length && dxf.filter((l) => l === 'SEQEND').length === lines.length, 'the DXF has a POLYLINE per contour');
check(dxf.filter((l) => l === 'VERTEX').length === lines.reduce((s, l) => s + l.points.length / 2, 0), 'the DXF has every vertex');
const shade = hillshade(grid);
check(shade.data.length === grid.width * grid.height * 4, 'the hillshade has a pixel per square');
const svg = contoursSvg(grid, lines, { interval: 0.5, title: 'test', background: { href: 'data:image/png;base64,' } });
check(svg.startsWith('<svg') && svg.includes('<image') && svg.includes('every 0.5 m') && /<text[^>]*>\d/.test(svg), 'the SVG has the hillshade, contours, labels and interval');

// Georeferenced: the same heights in the moved frame.
const placed = { yaw: 0.5, tx: 1000, ty: -2000 };
const moved = terrainGrid(cloud, count, ground, { placed });
const c = Math.cos(placed.yaw), s = Math.sin(placed.yaw);
let movedOff = 0, movedN = 0;
for (let j = 0; j < moved.height; j += 7) for (let i = 0; i < moved.width; i += 7) {
  const v = moved.z[j * moved.width + i];
  if (Number.isNaN(v)) continue;
  const u = moved.minX + (i + 0.5) * moved.cell - placed.tx, w = moved.minY + (j + 0.5) * moved.cell - placed.ty;
  const x = c * u + s * w, y = -s * u + c * w;
  if (Math.abs(x) > 29 || Math.abs(y) > 19 || inBuilding(x, y)) continue;
  movedN++;
  if (Math.abs(v - truth(x, y)) > 0.35) movedOff++;
}
check(movedN > 100 && movedOff === 0, `georeferenced, the grid holds the same heights (${movedOff} of ${movedN} off)`);
check(terrainGrid(new Float32Array(0), 0, ground) === null, 'no points, no grid');

if (failures.length) {
  console.error(`terrain_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`terrain_check: ok (grid ${grid.width} x ${grid.height}, RMS ${rms.toFixed(3)} m, ${lines.length} contours, ${closed.length} closed on the hill)`);
