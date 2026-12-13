// Checks the page's wall plan (docs/demo/site_plan.js) on a synthetic site: a 20 m x 12 m building
// turned 20 degrees on gently sloping ground, with a tree, a parked car and a pole next to it. The
// plan must hold the building's four walls, at the right place, length and height, and nothing else; the
// same points in another order must give the same plan; the SVG and DXF must carry those walls.
//
//   node web/site_plan_check.mjs
import { sitePlan, planSvg, planDxf, topView } from '../docs/demo/site_plan.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

// A seeded generator, so that the site is the same on every run.
let seed = 12345;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const noise = (s) => (random() + random() + random() - 1.5) * s;

const groundZ = (x, y) => 0.02 * x - 0.01 * y;
const points = [];
const add = (x, y, z) => points.push(x + noise(0.02), y + noise(0.02), z + noise(0.02));

// Ground, 80 m square.
for (let x = -40; x <= 40; x += 0.4) for (let y = -40; y <= 40; y += 0.4) add(x, y, groundZ(x, y));
// The building: corners of a 20 x 12 rectangle centred on (0, 0), turned by 20 degrees; walls 6 m tall.
const yaw = 20 * Math.PI / 180, c = Math.cos(yaw), s = Math.sin(yaw);
const turn = (u, v) => [c * u - s * v, s * u + c * v];
const corners = [[-10, -6], [10, -6], [10, 6], [-10, 6]].map(([u, v]) => turn(u, v));
for (let k = 0; k < 4; k++) {
  const [x0, y0] = corners[k], [x1, y1] = corners[(k + 1) % 4];
  const n = Math.round(Math.hypot(x1 - x0, y1 - y0) / 0.08);
  for (let i = 0; i <= n; i++) {
    const x = x0 + (x1 - x0) * i / n, y = y0 + (y1 - y0) * i / n, g = groundZ(x, y);
    for (let z = 0; z <= 6; z += 0.15) add(x, y, g + z);
  }
}
// A tree: a trunk to 2 m and a 2.5 m crown around 4.5 m, 6 m east of the building.
const tree = [20, 0];
for (let k = 0; k < 400; k++) {
  const a = random() * 2 * Math.PI;
  add(tree[0] + 0.15 * Math.cos(a), tree[1] + 0.15 * Math.sin(a), groundZ(...tree) + random() * 2.2);
}
for (let k = 0; k < 6000; k++) {
  const u = random() * 2 - 1, a = random() * 2 * Math.PI, r = 2.5 * Math.cbrt(random());
  const h = Math.sqrt(1 - u * u);
  add(tree[0] + r * h * Math.cos(a), tree[1] + r * h * Math.sin(a), groundZ(...tree) + 4.5 + r * u);
}
// A parked car (a 4.5 x 1.8 x 1.5 m box) and a pole (8 m tall).
const car = [-5, -18];
for (let u = -2.25; u <= 2.25; u += 0.1) for (let v = -0.9; v <= 0.9; v += 0.1) {
  for (let z = 0.3; z <= 1.5; z += 0.1) {
    if (Math.abs(u) > 2.2 || Math.abs(v) > 0.85 || z > 1.45) add(car[0] + u, car[1] + v, groundZ(...car) + z);
  }
}
const pole = [-20, 15];
for (let z = 0; z <= 8; z += 0.05) for (let a = 0; a < 6; a++) {
  add(pole[0] + 0.1 * Math.cos(a), pole[1] + 0.1 * Math.sin(a), groundZ(...pole) + z);
}
const cloud = Float32Array.from(points);

const plan = sitePlan(cloud);
const walls = plan.segments;
check(walls.length === 4, `4 walls (got ${walls.length}: ${walls.map((w) => w.length.toFixed(1)).join(', ')})`);
// Each building side has one wall along it, about as long, and each wall lies on a side.
const distance = (px, py, [x0, y0], [x1, y1]) => {
  const dx = x1 - x0, dy = y1 - y0, t = Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / (dx * dx + dy * dy)));
  return Math.hypot(px - x0 - t * dx, py - y0 - t * dy);
};
for (let k = 0; k < 4; k++) {
  const a = corners[k], b = corners[(k + 1) % 4], side = Math.hypot(b[0] - a[0], b[1] - a[1]);
  const on = walls.filter((w) => distance(w.x0, w.y0, a, b) < 0.3 && distance(w.x1, w.y1, a, b) < 0.3);
  check(on.length === 1, `side ${k} (${side} m) has one wall (got ${on.length})`);
  if (on.length === 1) check(Math.abs(on[0].length - side) < 0.8, `side ${k}: ${on[0].length.toFixed(2)} m, not ${side} m`);
}
for (const w of walls) {
  const lies = [0, 1, 2, 3].some((k) => distance((w.x0 + w.x1) / 2, (w.y0 + w.y1) / 2, corners[k], corners[(k + 1) % 4]) < 0.3);
  check(lies, `wall (${w.x0.toFixed(1)}, ${w.y0.toFixed(1)})-(${w.x1.toFixed(1)}, ${w.y1.toFixed(1)}) lies on the building`);
  check(Math.abs(w.z - groundZ((w.x0 + w.x1) / 2, (w.y0 + w.y1) / 2)) < 0.3, `wall stands on the ground (z ${w.z.toFixed(2)})`);
  check(Math.abs(w.height - 6) < 0.4, `wall is as high as the building, 6 m (${w.height.toFixed(2)} m)`);
}
// The main direction is the building's, modulo 90 degrees.
const off = ((plan.mainDirection - yaw) % (Math.PI / 2) + Math.PI / 2) % (Math.PI / 2);
check(Math.min(off, Math.PI / 2 - off) < 1 * Math.PI / 180, `main direction ${(plan.mainDirection * 180 / Math.PI).toFixed(2)} deg, not 20`);

// The same points in another order give the same plan.
const order = Array.from({ length: cloud.length / 3 }, (_, i) => i);
for (let i = order.length - 1; i > 0; i--) {
  const j = Math.floor(random() * (i + 1));
  [order[i], order[j]] = [order[j], order[i]];
}
const shuffled = new Float32Array(cloud.length);
order.forEach((from, to) => shuffled.set(cloud.subarray(3 * from, 3 * from + 3), 3 * to));
check(JSON.stringify(sitePlan(shuffled).segments) === JSON.stringify(walls), 'the plan does not depend on the point order');

// No points, no walls.
check(sitePlan(new Float32Array(0)).segments.length === 0, 'an empty map has no walls');

// The exports.
const view = topView(cloud);
check(view && view.width > 0 && view.data.length === view.width * view.height * 4, 'top view has pixels');
const svg = planSvg(walls, { trajectory: [-30, -30, 30, -30], title: 'a <test> & plan', background: { href: 'data:image/png;base64,', minX: view.minX, minY: view.minY, maxX: view.maxX, maxY: view.maxY } });
check(svg.startsWith('<svg') && svg.trimEnd().endsWith('</svg>'), 'SVG is one <svg> element');
check((svg.match(/<line /g) || []).length === walls.length + 3, 'SVG has one line per wall (and three for the scale bar)');
check((svg.match(/ m<\/text>/g) || []).length === walls.length + 1, 'SVG labels every wall over 8 m (and the scale bar)');
const size = (text) => text.match(/width="(\d+)" height="(\d+)"/).slice(1).map(Number);
check(Math.max(...size(svg)) >= 1200 && Math.max(...size(svg)) <= 2000, `SVG shown 1200-2000 px on its longer side (${size(svg)})`);
const huge = size(planSvg([{ x0: 0, y0: 0, x1: 5000, y1: 0, length: 5000 }]));
check(huge[0] === 2000, `a large plan at most 2000 px (${huge})`);
const vb = svg.match(/viewBox="[^ ]+ [^ ]+ ([^ ]+) ([^"]+)"/).slice(1).map(Number);
check(Math.abs(size(svg)[0] / size(svg)[1] - vb[0] / vb[1]) < 0.02, 'its shape that of the plan');
check(svg.includes('a &lt;test&gt; &amp; plan') && svg.includes('<polyline') && svg.includes('<image'), 'SVG has the title, trajectory and background');
const dxf = planDxf(walls).split('\n');
check(dxf.filter((l) => l === 'LINE').length === walls.length, 'DXF has one LINE per wall');
check(dxf[dxf.length - 2] === 'EOF', 'DXF ends with EOF');
const first = dxf.indexOf('LINE');
const field = (code) => Number(dxf[dxf.indexOf(code, first) + 1]);
check(Math.abs(field('10') - walls[0].x0) < 1e-3 && Math.abs(field('21') - walls[0].y1) < 1e-3, 'DXF coordinates are the walls\'');
check(Math.abs(field('39') - walls[0].height) < 1e-3, 'DXF thickness is the wall height');

if (failures.length) {
  console.error(`site_plan_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`site_plan_check: ok (${walls.length} walls: ${walls.map((w) => w.length.toFixed(2)).join(', ')} m; ${plan.wallCells} wall cells)`);
