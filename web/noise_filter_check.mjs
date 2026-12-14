// Checks the page's stray-point finder (docs/demo/noise_filter.js) on a synthetic site: ground, a
// wall and a tree crown keep all their points; lone points in the air and a small clump of them are
// stray; a sparse row of points far from the path is kept once the path is given (the link grows
// with the distance) and is stray without it; the same points in another order give the same
// flags. Also the 'voxels' edit (map_edit.js applyEdits) that replays a deletion of thinned points
// on every point of an opened map.
//
//   node web/noise_filter_check.mjs
import { STRAY_LEVELS, strayPoints, strayPointsAlongPath, rangeFromPath } from '../docs/demo/noise_filter.js';
import { applyEdits } from '../docs/demo/map_edit.js';
import { voxelKey } from '../docs/demo/voxel_thin.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

let seed = 7;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);

const points = [];
const kinds = [];
const add = (kind, x, y, z) => { points.push(x, y, z); kinds.push(kind); };
// Ground 60 x 20 m (every 0.2 m), a wall along it, a tree crown.
for (let x = -30; x <= 30; x += 0.2) for (let y = -10; y <= 10; y += 0.2) add('ground', x, y, 0.02 * (random() - 0.5));
for (let x = -20; x <= 20; x += 0.1) for (let z = 0; z <= 5; z += 0.1) add('wall', x, 8, z);
for (let k = 0; k < 3000; k++) {
  const u = random() * 2 - 1, a = random() * 2 * Math.PI, r = 2 * Math.cbrt(random()), h = Math.sqrt(1 - u * u);
  add('tree', 10 + r * h * Math.cos(a), -5 + r * h * Math.sin(a), 5 + r * u);
}
// Noise: lone points 3-20 m up, and a clump of 4 points.
for (let k = 0; k < 40; k++) add('lone', -25 + 50 * random(), -8 + 16 * random(), 12 + 8 * random());
for (let k = 0; k < 4; k++) add('clump', 0.1 * k, 0, 25);
// A sparse row 80 m from the path (y = 80), a point every 1.6 m, 40 m long.
for (let x = -20; x <= 20; x += 1.6) add('far', x, 80, 3);
const cloud = Float32Array.from(points);
const count = kinds.length;
const path = [];
for (let x = -30; x <= 30; x += 0.5) path.push(x, 0, 1.5);

const tally = (flags) => {
  const out = {};
  for (let i = 0; i < count; i++) {
    out[kinds[i]] = out[kinds[i]] || [0, 0];
    out[kinds[i]][0] += flags[i];
    out[kinds[i]][1] += 1;
  }
  return out;
};
for (const level of Object.keys(STRAY_LEVELS)) {
  const flags = strayPointsAlongPath(cloud, count, path, STRAY_LEVELS[level]);
  const t = tally(flags);
  for (const kind of ['ground', 'wall', 'tree', 'far']) check(t[kind][0] === 0, `${level}: no ${kind} point is stray (${t[kind][0]} are)`);
  check(t.lone[0] === t.lone[1], `${level}: every lone point is stray (${t.lone[0]} of ${t.lone[1]})`);
  check(t.clump[0] === t.clump[1], `${level}: the clump of 4 is stray (${t.clump[0]})`);
}
// Without the path the far row is judged at the base link, and is stray.
const plain = tally(strayPoints(cloud, count, { link: 1.0, minCluster: 10 }));
check(plain.far[0] === plain.far[1], `without the path the far row is stray (${plain.far[0]} of ${plain.far[1]})`);
check(plain.wall[0] === 0 && plain.ground[0] === 0, 'without the path the wall and ground stay');
// The distance from the path.
const range = rangeFromPath(Float32Array.of(0, 80, 3, 0, 0, 1.5), 2, path);
check(Math.abs(range[0] - 80) < 4 && range[1] < 4, `distance from the path (${range[0].toFixed(1)}, ${range[1].toFixed(1)})`);

// Order does not matter.
const flags = strayPointsAlongPath(cloud, count, path, STRAY_LEVELS.normal);
const order = Array.from({ length: count }, (_, i) => i);
for (let i = count - 1; i > 0; i--) { const j = Math.floor(random() * (i + 1)); [order[i], order[j]] = [order[j], order[i]]; }
const shuffled = new Float32Array(cloud.length);
order.forEach((from, to) => shuffled.set(cloud.subarray(3 * from, 3 * from + 3), 3 * to));
const again = strayPointsAlongPath(shuffled, count, path, STRAY_LEVELS.normal);
check(order.every((from, to) => again[to] === flags[from]), 'the flags do not depend on the point order');
check(strayPoints(new Float32Array(0), 0).length === 0, 'no points, no flags');
check(strayPoints(Float32Array.of(0, 0, 0, NaN, 0, 0), 2, { minCluster: 1 })[1] === 1, 'a point that is not a number is stray');

// The 'voxels' edit: deleting thinned points deletes their voxels of the full map.
const voxel = 0.5, inv = 1 / voxel;
const full = Float32Array.from([0.1, 0.1, 0.1, 0.4, 0.2, 0.3, 0.6, 0.1, 0.1, 5.1, 5.1, 5.1, 5.2, 5.4, 5.3]);
const left = applyEdits(full, 5, [{ type: 'voxels', voxel, keys: [voxelKey(0.2, 0.2, 0.2, inv), voxelKey(5.3, 5.3, 5.3, inv)] }]);
check(left.length === 3 && left[0] === full[6], `the 'voxels' edit leaves the one point outside the deleted voxels (${left.length / 3} left)`);

if (failures.length) {
  console.error(`noise_filter_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
const t = tally(flags);
console.log(`noise_filter_check: ok (normal: ${Object.entries(t).map(([k, [s, n]]) => `${k} ${s}/${n}`).join(', ')})`);
