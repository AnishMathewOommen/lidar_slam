// Checks the page's sections (docs/demo/sections.js) on a synthetic room: a 10 m x 6 m room with
// 3 m walls on a sloping floor and a table 0.75 m high. Cut across at 1.2 m above the floor, only
// the walls remain (every square on the room's outline, none inside); cut upright along a line
// across the room, the two walls stand at the right distances and heights, unfolded across a bend.
// The same points in another order give the same drawing; the SVG and DXF carry every square.
//
//   node web/sections_check.mjs
import { horizontalSlice, sectionDxf, sectionSvg, thinCells, verticalSection } from '../docs/demo/sections.js';
import { SITE_PLAN_DEFAULTS, groundModel } from '../docs/demo/site_plan.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

const floorZ = (x, y) => 0.03 * x + 0.01 * y;
const points = [];
const add = (x, y, z) => points.push(x, y, z);
for (let x = -8; x <= 18; x += 0.1) for (let y = -8; y <= 14; y += 0.1) add(x, y, floorZ(x, y));  // floor
const corners = [[0, 0], [10, 0], [10, 6], [0, 6]];
for (let k = 0; k < 4; k++) {
  const [x0, y0] = corners[k], [x1, y1] = corners[(k + 1) % 4];
  const n = Math.round(Math.hypot(x1 - x0, y1 - y0) / 0.04);
  for (let i = 0; i <= n; i++) {
    const x = x0 + (x1 - x0) * i / n, y = y0 + (y1 - y0) * i / n;
    for (let z = 0; z <= 3; z += 0.04) add(x, y, floorZ(x, y) + z);
  }
}
for (let x = 4; x <= 6; x += 0.05) for (let y = 2; y <= 3; y += 0.05) add(x, y, floorZ(x, y) + 0.75);  // table
const cloud = Float32Array.from(points);
const count = cloud.length / 3;
const ground = groundModel(cloud, count, SITE_PLAN_DEFAULTS);

// Across at 1.2 m: the room's outline.
const slice = horizontalSlice(cloud, count, ground, { height: 1.2, thickness: 0.1 });
const xy = new Float32Array((slice.length / 3) * 2);
for (let p = 0; p < slice.length / 3; p++) { xy[2 * p] = slice[3 * p]; xy[2 * p + 1] = slice[3 * p + 1]; }
const cells = thinCells(xy, 0.05);
const onOutline = (x, y) => Math.min(Math.abs(x), Math.abs(x - 10), Math.abs(y), Math.abs(y - 6)) < 0.08 &&
  x > -0.1 && x < 10.1 && y > -0.1 && y < 6.1;
let off = 0;
for (let k = 0; k < cells.length; k += 2) if (!onOutline(cells[k], cells[k + 1])) off++;
check(off === 0, `every square of the slice is on the walls (${off} of ${cells.length / 2} are not)`);
// About one square per 5 cm of the 32 m outline (a wall can straddle two rows of squares).
check(cells.length / 2 >= 600 && cells.length / 2 <= 1400, `the slice covers the outline (${cells.length / 2} squares)`);
for (const [x, y] of [[5, 0], [10, 3], [5, 6], [0, 3]]) {
  let near = false;
  for (let k = 0; k < cells.length; k += 2) if (Math.hypot(cells[k] - x, cells[k + 1] - y) < 0.1) near = true;
  check(near, `the slice has the wall at (${x}, ${y})`);
}
const low = horizontalSlice(cloud, count, ground, { height: 0.75, thickness: 0.1 });
let table = 0;
for (let p = 0; p < low.length / 3; p++) if (low[3 * p] > 4.2 && low[3 * p] < 5.8 && low[3 * p + 1] > 2.2 && low[3 * p + 1] < 2.8) table++;
check(table > 100, `a slice at 0.75 m holds the table (${table} points)`);

// Upright along y = 3 from x = -2 to 5, then on to (5, 10): the west wall at 2 m along the line,
// the north wall at 7 + 3 = 10 m, each 3 m high above the floor.
const path = [[-2, 3], [5, 3], [5, 10]];
const section = verticalSection(cloud, count, path, { width: 0.2 });
check(section.legs.length === 2 && Math.abs(section.legs[0] - 7) < 1e-6 && Math.abs(section.legs[1] - 7) < 1e-6, 'the section has its two legs');
const wallAt = (s0) => {
  let lo = Infinity, hi = -Infinity, n = 0;
  for (let k = 0; k < section.uv.length; k += 2) {
    if (Math.abs(section.uv[k] - s0) > 0.1) continue;
    lo = Math.min(lo, section.uv[k + 1]); hi = Math.max(hi, section.uv[k + 1]); n++;
  }
  return { n, rise: hi - lo };
};
for (const [s0, name, base] of [[2, 'west', floorZ(0, 3)], [10, 'north', floorZ(5, 6)]]) {
  const w = wallAt(s0);
  check(w.n > 50 && Math.abs(w.rise - 3) < 0.15, `the ${name} wall stands 3 m high at ${s0} m along the line (${w.n} points, ${w.rise.toFixed(2)} m)`);
  check(base > -1, 'floor height');
}
let outside = 0;
for (let k = 0; k < section.xyz.length; k += 3) {
  const x = section.xyz[k], y = section.xyz[k + 1];
  const d = y < 3.15 && x < 5 ? Math.abs(y - 3) : Math.abs(x - 5);
  if (d > 0.1 + 1e-6) outside++;
}
check(outside === 0, `every section point is within the width of the line (${outside} are not)`);

// Order does not matter.
let seed = 3;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const order = Array.from({ length: count }, (_, i) => i);
for (let i = count - 1; i > 0; i--) { const j = Math.floor(random() * (i + 1)); [order[i], order[j]] = [order[j], order[i]]; }
const shuffled = new Float32Array(cloud.length);
order.forEach((from, to) => shuffled.set(cloud.subarray(3 * from, 3 * from + 3), 3 * to));
const again = verticalSection(shuffled, count, path, { width: 0.2 });
check(thinCells(again.uv, 0.05).join() === thinCells(section.uv, 0.05).join(), 'the section does not depend on the point order');

// The drawings.
const svg = sectionSvg(cells, { cell: 0.05, kind: 'plan', title: 'a <slice>' });
check(svg.startsWith('<svg') && svg.trimEnd().endsWith('</svg>') && svg.includes('a &lt;slice&gt;'), 'the slice SVG is one <svg> with its title');
check((svg.match(/M[-\d.]+ [-\d.]+h/g) || []).length === cells.length / 2, 'the slice SVG draws every square');
const elevation = thinCells(section.uv, 0.05);
const esvg = sectionSvg(elevation, { cell: 0.05, kind: 'elevation', marks: [7] });
check(/>\d+ m<\/text>/.test(esvg) && esvg.includes('stroke-dasharray'), 'the section SVG has height lines and the bend');
const dxf = sectionDxf(cells, { kind: 'plan', z: 1.2 }).split('\n');
check(dxf.filter((l) => l === 'POINT').length === cells.length / 2 && dxf[dxf.length - 2] === 'EOF', 'the slice DXF has a POINT per square');
const edxf = sectionDxf(elevation, { kind: 'elevation' }).split('\n');
const first = edxf.indexOf('POINT');
check(Number(edxf[first + 6]) === 0 && Math.abs(Number(edxf[first + 8]) - elevation[1]) < 1e-3, 'the section DXF stands upright (y 0, z the height)');
check(thinCells(new Float32Array(0), 0.05).length === 0 && sectionSvg(new Float32Array(0), { cell: 0.05 }).includes('</svg>'), 'an empty section');

if (failures.length) {
  console.error(`sections_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`sections_check: ok (slice: ${cells.length / 2} squares on the walls; section: ${section.xyz.length / 3} points, ${elevation.length / 2} squares)`);
