// Checks the tree and pole structure (docs/demo/tree_structure.js) on made-up trees whose sizes are
// known: a leaning trunk seen from one side only (half its round), a tree with an egg-shaped crown,
// and a pole. The diameter at breast height, the lean and its direction, the height and the crown
// come out within a little of what they were made; a stem seen over too little of its round has no
// diameter.
//
//   node web/tree_structure_check.mjs
import assert from 'node:assert/strict';
import { convexHull, fitCircle, measureAll } from '../docs/demo/tree_structure.js';
import { findPoles, growCrowns, polesCsv } from '../docs/demo/poles.js';
import { classifyPoints } from '../docs/demo/classify.js';

let seed = 11;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const noise = (s) => s * (random() + random() + random() - 1.5);
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} (want ${b} ± ${tol})`);

// The circle fit alone: a full circle, and half of one.
{
  const xy = [];
  for (let a = 0; a < 2 * Math.PI; a += 0.1) xy.push(3 + 0.25 * Math.cos(a) + noise(0.003), -2 + 0.25 * Math.sin(a) + noise(0.003));
  const c = fitCircle(xy);
  near(c.r, 0.25, 0.003, 'full circle radius');
  near(c.arc, 360, 10, 'full circle arc');
  const half = [];
  for (let a = 0; a < Math.PI; a += 0.05) half.push(0.18 * Math.cos(a) + noise(0.003), 0.18 * Math.sin(a) + noise(0.003));
  half.push(1, 1, -1, 0.5);  // two strays, left out
  const h = fitCircle(half);
  near(h.r, 0.18, 0.006, 'half circle radius');
  near(h.arc, 180, 15, 'half circle arc');
  near(Math.abs(convexHull([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]).length), 4, 0, 'hull of a square');
}

const pts = [];
const add = (x, y, z) => pts.push(x, y, z);
// Flat ground, 40 m x 30 m.
for (let x = -20; x < 20; x += 0.15) for (let y = -15; y < 15; y += 0.15) add(x + 0.1 * random(), y + 0.1 * random(), noise(0.02));
// A stem: radius r, from (x, y) leaning `lean` degrees towards `azimuth`, seen over `from`..`to`
// radians of its round, points every ~2 cm.
const stem = (x, y, r, h0, h1, lean, azimuth, from = 0, to = 2 * Math.PI) => {
  const t = Math.tan((lean * Math.PI) / 180), ax = t * Math.cos((azimuth * Math.PI) / 180), ay = t * Math.sin((azimuth * Math.PI) / 180);
  for (let h = h0; h < h1; h += 0.02) {
    for (let a = from; a < to; a += 0.02 / r) {
      add(x + ax * h + r * Math.cos(a) + noise(0.005), y + ay * h + r * Math.sin(a) + noise(0.005), h);
    }
  }
};
// Tree A: trunk r 0.18 m leaning 4° towards +x, seen from the -y side only; a crown ball above.
stem(-8, 0, 0.18, 0, 4.5, 4, 0, Math.PI, 2 * Math.PI);
const leanX = Math.tan((4 * Math.PI) / 180);
for (let k = 0; k < 5000; k++) {
  const u = random() * 2 * Math.PI, v = Math.acos(2 * random() - 1), r = 2.2 * Math.cbrt(random());
  add(-8 + leanX * 7 + r * Math.sin(v) * Math.cos(u), r * Math.sin(v) * Math.sin(u), 7 + r * Math.cos(v));
}
// Tree B: upright trunk r 0.25 m, seen all round; a crown ellipsoid (radii 3, 3, 2.5) centred at 8 m,
// filled throughout, so its volume is 4/3 π 3·3·2.5 = 94 m³, its top 10.5 m, its spread 6 m.
stem(6, 4, 0.25, 0, 5.5, 0, 0);
for (let k = 0; k < 20000; k++) {
  const u = random() * 2 * Math.PI, v = Math.acos(2 * random() - 1), r = Math.cbrt(random());
  add(6 + 3 * r * Math.sin(v) * Math.cos(u), 4 + 3 * r * Math.sin(v) * Math.sin(u), 8 + 2.5 * r * Math.cos(v));
}
// A pole: r 0.1 m, 7 m, upright.
stem(5, -8, 0.1, 0, 7, 0, 0);
// Tree C: like B but seen over only 60° of its trunk: no diameter.
stem(-6, -9, 0.2, 0, 4.5, 0, 0, 0, Math.PI / 3);
for (let k = 0; k < 4000; k++) {
  const u = random() * 2 * Math.PI, v = Math.acos(2 * random() - 1), r = 2 * Math.cbrt(random());
  add(-6 + r * Math.sin(v) * Math.cos(u), -9 + r * Math.sin(v) * Math.sin(u), 6.5 + r * Math.cos(v));
}
const points = Float32Array.from(pts);

const classified = classifyPoints(points);
const { items } = findPoles(points, { classified, members: true });
const crowns = growCrowns(points, classified, items);
const sizes = measureAll(points, items, crowns, classified);
const at = (x, y) => {
  const k = items.findIndex((it) => Math.hypot(it.x - x, it.y - y) < 0.8);
  assert.ok(k >= 0, `something at (${x}, ${y}): ${items.map((it) => `${it.kind}@${it.x.toFixed(1)},${it.y.toFixed(1)}`).join(' ')}`);
  return { it: items[k], s: sizes[k] };
};
const a = at(-8 + leanX * 1.3, 0), b = at(6, 4), p = at(5, -8), c = at(-6, -9);
const show = (n, { it, s }) => console.log(`  ${n}: ${it.kind} dbh ${s.dbh && (100 * s.dbh).toFixed(1)} cm (arc ${s.dbhArc && s.dbhArc.toFixed(0)}°) lean ${s.lean && s.lean.toFixed(1)}° az ${s.leanAzimuth && s.leanAzimuth.toFixed(0)} h ${s.height.toFixed(2)} base ${s.crownBase} crown ${s.crownDiameter && s.crownDiameter.toFixed(2)} m ${s.crownArea && s.crownArea.toFixed(1)} m² ${s.crownVolume && s.crownVolume.toFixed(1)} m³`);
show('A', a); show('B', b); show('pole', p); show('C', c);

assert.equal(a.it.kind, 'tree');
near(a.s.dbh, 0.36, 0.015, 'A: DBH from half the round');
near(a.s.dbhArc, 180, 20, 'A: arc');
near(a.s.lean, 4, 0.7, 'A: lean');
near(((a.s.leanAzimuth + 180) % 360) - 180, 0, 10, 'A: lean towards +x');
near(a.s.height, 9.2, 0.3, 'A: height');

assert.equal(b.it.kind, 'tree');
near(b.s.dbh, 0.5, 0.015, 'B: DBH');
near(b.s.lean, 0, 0.7, 'B: upright');
near(b.s.height, 10.5, 0.2, 'B: height');
near(b.s.crownDiameter, 6, 0.5, 'B: crown diameter');
near(b.s.crownArea, 28.3, 3, 'B: crown area');
near(b.s.crownVolume, 94, 15, 'B: crown volume');
assert.ok(b.s.crownBase >= 5 && b.s.crownBase <= 6, `B: crown base ${b.s.crownBase}`);

assert.equal(p.it.kind, 'pole');
near(p.s.dbh, 0.2, 0.01, 'pole: diameter');
near(p.s.lean, 0, 0.7, 'pole: upright');
near(p.s.height, 7, 0.2, 'pole: height');
assert.equal(p.s.crownArea, null, 'a pole has no crown');

assert.equal(c.s.dbh, null, 'C: a trunk seen over 60° has no diameter');
// The CSV: the sizes, and the way A leans turned with the saved frame (90°: +x becomes north).
const rows = (T) => polesCsv(items.map((it, k) => ({ ...it, ...sizes[k] })), { T }).trim().split('\n');
const head = rows(null)[1].split(',');
const col = (line, name) => line.split(',')[head.indexOf(name)];
const rowOf = (lines, k) => lines.find((l) => l.startsWith(`${k + 1},`));
const ka = items.indexOf(a.it), kc = items.indexOf(c.it);
near(Number(col(rowOf(rows(null), ka), 'dbh_cm')), 36, 1.5, 'CSV: A\'s DBH in cm');
near(Number(col(rowOf(rows(null), ka), 'lean_deg')), 4, 0.7, 'CSV: A\'s lean');
near(Number(col(rowOf(rows({ yaw: Math.PI / 2, tx: 0, ty: 0, tz: 0 }), ka), 'lean_toward_deg')) % 360, 90, 10, 'CSV: A leans north in the turned frame');
assert.equal(col(rowOf(rows(null), kc), 'dbh_cm'), '', 'CSV: no diameter is empty');
console.log(`tree structure OK: ${items.length} found`);
