// Checks the map's pieces and the kinds learnt from named ones (docs/demo/segments.js,
// docs/demo/boosting.js) on a made-up street of 144 things of six kinds (cars, trees, poles,
// people, bushes and signs) of many sizes, turned every way, some seen from one side only, sparse
// or dense, by a wall. Each thing is one piece; a model learnt from half of them names the other
// half right at least 90 % of the time, learns the same from the same examples, and works the same
// saved as JSON and read back.
//
//   node web/segments_check.mjs
import assert from 'node:assert/strict';
import { FEATURES, eigenSymmetric3, segmentObjects } from '../docs/demo/segments.js';
import { predictBoosting, trainBoosting } from '../docs/demo/boosting.js';
import { classifyPoints } from '../docs/demo/classify.js';
import { findPoles, growCrowns } from '../docs/demo/poles.js';

let seed = 5;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const between = (a, b) => a + (b - a) * random();

// The eigen solver on a known matrix: values 4, 2, 1.
{
  const { values, vectors } = eigenSymmetric3([3, 1, 0, 3, 0, 1]);
  assert.deepEqual(values.map((v) => Math.round(v * 1e9) / 1e9), [4, 2, 1]);
  assert.ok(Math.abs(Math.abs(vectors[0][0]) - Math.SQRT1_2) < 1e-9 && Math.abs(vectors[2][2]) > 1 - 1e-9);
}

const pts = [], truth = [];
const add = (x, y, z, t) => { pts.push(x, y, z); truth.push(t); };
// Flat ground, 100 m x 64 m, and a wall along y = 30.
for (let x = -50; x < 50; x += 0.2) for (let y = -32; y < 32; y += 0.2) add(x + 0.1 * random(), y + 0.1 * random(), 0.02 * (random() - 0.5), -1);
for (let x = -45; x < 45; x += 0.1) for (let z = 0; z < 6; z += 0.1) add(x, 30, z, -1);

// Each thing, at (cx, cy), turned by a, its points every `step` (sparser far from the sensor), its
// far side (+v) left out when `oneSide`.
const kinds = ['bush', 'car', 'person', 'pole', 'sign', 'tree'];
const things = [];
const make = (kind, cx, cy, t) => {
  const a = between(0, Math.PI), c = Math.cos(a), s = Math.sin(a), step = between(0.05, 0.12), oneSide = random() < 0.4;
  const put = (u, v, z) => { if (oneSide && v > 0.05) return; add(cx + c * u - s * v, cy + s * u + c * v, z + 0.01 * random(), t); };
  const cylinder = (r, z0, z1) => { for (let z = z0; z < z1; z += step) for (let q = 0; q < 2 * Math.PI; q += step / Math.max(r, 0.05)) put(r * Math.cos(q), r * Math.sin(q), z); };
  const blob = (n, rx, ry, rz, z0) => { for (let k = 0; k < n; k++) { const u = 2 * random() - 1, v = 2 * random() - 1, w = 2 * random() - 1; if (u * u + v * v + w * w > 1) { k--; continue; } put(rx * u, ry * v, z0 + rz * w); } };
  if (kind === 'car') {
    const L = between(3.6, 5.2), W = between(1.6, 2), H = between(1.3, 1.9);
    for (let u = -L / 2; u <= L / 2; u += step) for (let z = 0.3; z < H; z += step) { put(u, -W / 2, z); put(u, W / 2, z); }
    for (let v = -W / 2; v <= W / 2; v += step) for (let z = 0.3; z < H; z += step) { put(-L / 2, v, z); put(L / 2, v, z); }
    for (let u = -L / 3; u <= L / 3; u += step) for (let v = -W / 2; v <= W / 2; v += step) put(u, v, H);
  } else if (kind === 'tree') {
    const h = between(5, 14), trunk = between(0.1, 0.3), R = between(1.5, 4), base = between(1.8, 3.5);
    cylinder(trunk, 0, base + 0.5);
    blob(Math.round(between(1500, 5000)), R, R * between(0.8, 1.2), (h - base) / 2, (h + base) / 2);
  } else if (kind === 'pole') {
    cylinder(between(0.08, 0.2), 0, between(4, 10));
  } else if (kind === 'sign') {
    const h = between(2.2, 3.2), w = between(0.6, 1.2), b = between(0.5, 1);
    cylinder(0.04, 0, h - b);
    for (let u = -w / 2; u <= w / 2; u += step / 2) for (let z = h - b; z < h; z += step / 2) put(u, 0.08, z);
  } else if (kind === 'person') {
    const h = between(1.5, 1.9);
    blob(Math.round(between(150, 400)), 0.22, 0.15, h / 2 - 0.05, h / 2);
  } else if (kind === 'bush') {
    const r = between(0.5, 1.4);
    blob(Math.round(between(400, 1500)), r, r * between(0.7, 1.3), between(0.3, 0.8), between(0.4, 0.8));
  }
};
let t = 0;
for (let gx = -45; gx <= 45; gx += 6) {
  for (let gy = -26; gy <= 22; gy += 6) {
        const kind = kinds[t % kinds.length];
    things.push(kind);
    make(kind, gx + between(-0.5, 0.5), gy + between(-0.5, 0.5), t++);
  }
}
// Two trees whose crowns touch (and overlap a little), by the wall.
const pair = [things.length, things.length + 1];
for (const [k, cx] of [[pair[0], -2], [pair[1], 2.2]]) {
  for (let z = 0; z < 4; z += 0.05) for (let q = 0; q < 2 * Math.PI; q += 0.3) add(cx + 0.2 * Math.cos(q), 26 + 0.2 * Math.sin(q), z, k);
  for (let n = 0; n < 4000; n++) {
    const u = 2 * random() - 1, v = 2 * random() - 1, w = 2 * random() - 1;
    if (u * u + v * v + w * w > 1) { n--; continue; }
    add(cx + 2.4 * u, 26 + 2.4 * v, 6.5 + 2.5 * w, k);
  }
}
const points = Float32Array.from(pts);
const classified = classifyPoints(points);
const start = performance.now();
const { of, pieces } = segmentObjects(points, classified);
const took = performance.now() - start;

// Each thing is one piece: the piece holding most of its points holds (almost) only its points.
const owner = pieces.map((piece) => {
  const count = new Map();
  for (const p of piece.points) count.set(truth[p], (count.get(truth[p]) || 0) + 1);
  const [thing, n] = [...count].sort((a, b) => b[1] - a[1])[0];
  return { thing, pure: n / piece.points.length };
});
const found = new Map();
owner.forEach((o, k) => { if (o.thing >= 0 && (!found.has(o.thing) || pieces[k].points.length > pieces[found.get(o.thing)].points.length)) found.set(o.thing, k); });
const pairPieces = new Set(owner.map((o, k) => (pair.includes(o.thing) ? k : -1)).filter((k) => k >= 0));
assert.equal(pairPieces.size, 1, 'two touching crowns: one piece without the trees found');
for (const k of pairPieces) found.delete(owner[k].thing);
assert.ok(found.size >= things.length - 2, `${found.size} of ${things.length} things found as pieces`);
for (const [thing, k] of found) assert.ok(owner[k].pure > 0.97, `thing ${thing} (${things[thing]}) shares its piece: ${owner[k].pure}`);
const stray = owner.filter((o) => o.thing < 0).length;
{
  const items = findPoles(points, { classified, members: true }).items;
  const split = segmentObjects(points, classified, { owned: [...growCrowns(points, classified, items).values()] });
  for (const k of pair) {
    const own = split.pieces.filter((piece) => piece.points.filter((p) => truth[p] === k).length > 0.8 * piece.points.length && piece.points.length > 3000);
    assert.equal(own.length, 1, `with the trees found, tree ${k} of the pair is a piece of its own`);
  }
}
assert.ok(stray <= 3, `${stray} pieces of the ground or the wall`);
assert.ok(pieces.every((p) => p.features.length === FEATURES.length && p.features.every(Number.isFinite)), 'every feature a number');
assert.ok(pieces.every((p) => p.points.every((q) => of[q] === pieces.indexOf(p))), 'each point knows its piece');

// Learn from every other row of six things (one of each kind), name the rest.
const rows = [], names = [], tests = [];
for (const [thing, k] of [...found].sort((a, b) => a[0] - b[0])) {
  if (Math.floor(thing / kinds.length) % 2 === 0) { rows.push([...pieces[k].features]); names.push(things[thing]); } else tests.push([thing, k]);
}
const model = trainBoosting(rows, names, { features: FEATURES });
let right = 0;
const confused = {};
for (const [thing, k] of tests) {
  const { kind } = predictBoosting(model, pieces[k].features);
  if (kind === things[thing]) right++;
  else confused[`${things[thing]}→${kind}`] = (confused[`${things[thing]}→${kind}`] || 0) + 1;
}
const share = right / tests.length;
console.log(`  ${pieces.length} pieces in ${took.toFixed(0)} ms; learnt from ${rows.length}, named ${right} of ${tests.length} right (${(100 * share).toFixed(1)} %)${Object.keys(confused).length ? '; wrong: ' + JSON.stringify(confused) : ''}`);
assert.ok(share >= 0.9, `named ${(100 * share).toFixed(1)} % right`);
assert.equal(JSON.stringify(trainBoosting(rows, names, { features: FEATURES })), JSON.stringify(model), 'the same model from the same examples');
const back = JSON.parse(JSON.stringify(model));
for (const [, k] of tests) assert.deepEqual(predictBoosting(back, pieces[k].features), predictBoosting(model, pieces[k].features));
assert.deepEqual(model.features, FEATURES);
console.log(`segments OK: ${found.size} things as ${pieces.length} pieces, ${(100 * share).toFixed(1)} % named right`);
