// Checks the pole and tree list (docs/demo/poles.js) on a made-up street: sloping ground, a building
// wall, an 8 m pole, a lamp post with an arm, a 10 m tree, a parked car, a person, a hedge and a
// row of fence posts joined by a rail. The pole, the lamp and the tree are found where they stand,
// as tall as they are and of the right kind; the wall, the car, the person and the hedge are not.
// The CSV moves with the saved frame. In the LAS classes the tree's points are high vegetation.
//
//   node web/poles_check.mjs
import assert from 'node:assert/strict';
import { classTrees, findPoles, polesCsv } from '../docs/demo/poles.js';
import { LAS_CLASS, classifyPoints } from '../docs/demo/classify.js';

let seed = 7;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const pts = [];
const slope = (x, y) => 0.03 * x - 0.01 * y;
const add = (x, y, h) => pts.push(x, y, slope(x, y) + h);
// The ground, 60 m x 40 m.
for (let x = -30; x < 30; x += 0.15) for (let y = -20; y < 20; y += 0.15) add(x + 0.1 * random(), y + 0.1 * random(), 0.02 * (random() - 0.5));
// A building wall along y = 15, 8 m high.
for (let x = -25; x < 25; x += 0.08) for (let h = 0; h < 8; h += 0.08) add(x, 15 + 0.02 * random(), h);
// A cylinder (seen all round, as a map gathers it).
const cylinder = (cx, cy, r, h0, h1, step = 0.05) => {
  for (let h = h0; h < h1; h += step) for (let a = 0; a < 2 * Math.PI; a += 0.35) add(cx + r * Math.cos(a), cy + r * Math.sin(a), h + 0.01 * random());
};
cylinder(-10, 0, 0.15, 0, 8);              // the pole
cylinder(10, -5, 0.1, 0, 6);               // the lamp post
for (let d = 0; d < 1.8; d += 0.04) add(10 + d, -5, 6 - 0.05 * d);  // its arm
for (let k = 0; k < 40; k++) add(11.8 + 0.3 * random(), -5 + 0.3 * (random() - 0.5), 5.8 + 0.2 * random());  // its lamp
cylinder(0, 5, 0.2, 0, 4);                 // the tree's trunk
for (let k = 0; k < 6000; k++) {           // its crown, 5 m across, from 4 m to 10 m
  const u = random() * 2 * Math.PI, v = Math.acos(2 * random() - 1), r = 2.5 * Math.cbrt(random());
  add(r * Math.sin(v) * Math.cos(u), 5 + r * Math.sin(v) * Math.sin(u), 7 + 1.2 * r * Math.cos(v));
}
// A parked car: a box 4.5 m x 1.8 m, 1.5 m high.
for (let x = 15; x < 19.5; x += 0.08) for (let h = 0.3; h < 1.5; h += 0.08) { add(x, -12, h); add(x, -10.2, h); }
for (let y = -12; y < -10.2; y += 0.08) for (let h = 0.3; h < 1.5; h += 0.08) { add(15, y, h); add(19.5, y, h); }
// A person, 1.75 m.
cylinder(-18, -8, 0.2, 0, 1.75);
// A hedge, 1.2 m high and 0.6 m deep.
for (let x = -25; x < -15; x += 0.1) for (let h = 0; h < 1.2; h += 0.1) for (let d = 0; d < 0.6; d += 0.15) add(x + 0.05 * random(), 10 + d, h);
// A fence: posts every 2.5 m, 1.6 m high, with a rail and mesh between them.
for (let x = -5; x <= 10; x += 2.5) cylinder(x, -15, 0.05, 0, 1.6);
for (let x = -5; x < 10; x += 0.05) for (let h = 0.1; h < 1.6; h += 0.1) add(x, -15, h);
const points = Float32Array.from(pts);

const { items } = findPoles(points);
const at = (x, y) => items.find((it) => Math.hypot(it.x - x, it.y - y) < 0.5);
const pole = at(-10, 0), lamp = at(10, -5), tree = at(0, 5);
assert.ok(pole, 'the pole is found');
assert.equal(pole.kind, 'pole');
assert.ok(Math.abs(pole.height - 8) < 0.2, `pole height ${pole.height}`);
assert.ok(Math.abs(pole.z - slope(-10, 0)) < 0.1, `pole ground ${pole.z}`);
assert.ok(pole.width >= 0.2 && pole.width <= 0.5, `pole width ${pole.width}`);
assert.ok(lamp, 'the lamp post is found');
assert.equal(lamp.kind, 'pole', 'a lamp\'s arm reaches one way: still a pole');
assert.ok(Math.abs(lamp.height - 6) < 0.3, `lamp height ${lamp.height}`);
assert.ok(tree, 'the tree is found');
assert.equal(tree.kind, 'tree');
assert.ok(Math.abs(tree.height - 10) < 0.5, `tree height ${tree.height}`);
const others = items.filter((it) => it !== pole && it !== lamp && it !== tree);
assert.equal(others.length, 0, `nothing else: ${JSON.stringify(others.map((it) => [it.kind, it.x.toFixed(1), it.y.toFixed(1), it.height.toFixed(1)]))}`);
assert.deepEqual(items.map((it) => it.kind), ['tree', 'pole', 'pole'], 'tallest first');

// The CSV, in the map frame and moved into a saved frame (turned 90°, moved, raised).
const csv = polesCsv(items, { title: 'test' }).trim().split('\n');
assert.equal(csv[0], '# test');
assert.ok(csv[2].startsWith('id,kind,x,y,ground_z,height,stem_width,dbh_cm,'), csv[2]);
assert.equal(csv.length, 3 + items.length);
const row = csv.find((l) => l.split(',')[1] === 'pole' && Math.abs(Number(l.split(',')[2]) + 10) < 0.5).split(',').map(Number);
assert.ok(Math.abs(row[5] - 8) < 0.2);
const T = { yaw: Math.PI / 2, tx: 500000, ty: 4000000, tz: 30 };
const placed = polesCsv(items, { T, frame: 'EPSG:32654' }).trim().split('\n');
assert.equal(placed[0], '# frame: EPSG:32654');
const moved = placed.find((l) => l.startsWith(`${row[0]},`)).split(',').map(Number);
assert.ok(Math.abs(moved[2] - (500000 - pole.y)) < 1e-3 && Math.abs(moved[3] - (4000000 + pole.x)) < 1e-3, 'turned and moved');
assert.ok(Math.abs(moved[4] - (pole.z + 30)) < 1e-3, 'raised');
assert.equal(moved[5], row[5], 'heights do not move');

// LAS classes: the tree's points high vegetation, the pole's and the car's not, the counts kept.
const classified = classifyPoints(points);
const before = { ...classified.counts };
assert.equal(classTrees(points, classified), 1, 'one tree');
const n = points.length / 3;
let crown = 0, crownVeg = 0, poleVeg = 0, carVeg = 0, total = 0;
for (let p = 0; p < n; p++) {
  const x = points[3 * p], y = points[3 * p + 1], h = points[3 * p + 2] - slope(x, y);
  const veg = classified.classes[p] === LAS_CLASS.highVegetation;
  if (veg) total++;
  if (Math.hypot(x, y - 5) < 2.5 && h > 4.5) { crown++; if (veg) crownVeg++; }
  if (Math.hypot(x + 10, y) < 0.3 && veg) poleVeg++;
  if (x >= 15 && x <= 19.5 && y >= -12 && y <= -10.2 && veg) carVeg++;
}
assert.ok(crownVeg > 0.95 * crown, `the crown is high vegetation (${crownVeg} of ${crown})`);
assert.equal(poleVeg + carVeg, 0, 'the pole and the car are not');
assert.equal(classified.counts.vegetation, total);
assert.equal(classified.counts.unclassified, before.unclassified - total);
assert.equal(classified.counts.ground, before.ground);

assert.deepEqual(findPoles(new Float32Array(0)).items, []);
console.log(`poles OK: ${items.length} found (pole ${pole.height.toFixed(2)} m, lamp ${lamp.height.toFixed(2)} m, tree ${tree.height.toFixed(2)} m), nothing else; CSV in the saved frame; ${crownVeg} of ${crown} crown points high vegetation`);
