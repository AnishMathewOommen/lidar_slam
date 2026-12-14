// Checks docs/demo/voxel_thin.js, which keeps the browser map within its point budget:
// - VoxelSet agrees with a JS Set over growth and clear;
// - voxelKey separates neighbouring voxels, negative coordinates included;
// - LiveThinner keeps one point per voxel within a block of frames, and a revisit in a later block;
// - thinToFit keeps everything that fits, and otherwise grows the voxel until it fits.
//
//   node web/voxel_thin_check.mjs
import assert from 'node:assert/strict';
import { BLOCK_FRAMES, LiveThinner, START_VOXEL, VoxelSet, thinRange, thinToFit, voxelKey } from '../docs/demo/voxel_thin.js';

let seed = 7;
const rand = () => ((seed = (Math.imul(seed, 1103515245) + 12345) >>> 0) / 4294967296);

// VoxelSet against Set.
const set = new VoxelSet(4);
for (let round = 0; round < 3; round++) {
  const ref = new Set();
  for (let i = 0; i < 50000; i++) {
    const key = Math.floor(rand() * 2 ** 51) % (round === 2 ? 3000 : 2 ** 51);
    assert.equal(set.add(key), !ref.has(key));
    ref.add(key);
  }
  assert.equal(set.size, ref.size);
  set.clear();
  assert.equal(set.size, 0);
}

// Keys: neighbours differ, the same voxel matches, negatives work.
const inv = 1 / 0.05;
assert.equal(voxelKey(0.01, 0.02, 0.03, inv), voxelKey(0.04, 0.0, 0.049, inv));
assert.notEqual(voxelKey(0.01, 0, 0, inv), voxelKey(0.06, 0, 0, inv));
assert.notEqual(voxelKey(-0.01, 0, 0, inv), voxelKey(0.01, 0, 0, inv));
assert.notEqual(voxelKey(0, -0.01, 0, inv), voxelKey(0, 0.01, 0, inv));
assert.notEqual(voxelKey(0, 0, -0.01, inv), voxelKey(0, 0, 0.01, inv));
assert.ok(Number.isSafeInteger(voxelKey(-1e4, 1e4, -50, inv)));

// A wall seen by 100 frames: one block keeps it once, the next block once more.
const thinner = new LiveThinner(START_VOXEL, BLOCK_FRAMES);
const wall = [];
for (let i = 0; i < 2000; i++) wall.push([rand() * 4, 0.5 + rand() * 0.001, rand() * 2]);
let kept = [0, 0];
for (let frame = 0; frame < 2 * BLOCK_FRAMES; frame++) {
  for (const [x, y, z] of wall) {
    if (thinner.keep(x + (rand() - 0.5) * 0.01, y, z + (rand() - 0.5) * 0.01, frame)) kept[Math.floor(frame / BLOCK_FRAMES)] += 1;
  }
}
const cells = 4 / START_VOXEL * 2 / START_VOXEL; // the wall's voxels (one layer thick)
assert.ok(kept[0] <= cells * 2 && kept[0] > cells * 0.5, `block 0 keeps about one point per voxel: ${kept[0]} for ${cells}`);
assert.ok(Math.abs(kept[1] - kept[0]) < kept[0] * 0.2, `the next block keeps the revisit: ${kept}`);
assert.ok(kept[0] + kept[1] < wall.length * 2 * BLOCK_FRAMES / 20, 'repeats are what is dropped');

// thinRange / thinToFit.
const n = 200000;
const xyz = new Float32Array(n * 3);
for (let i = 0; i < n * 3; i++) xyz[i] = rand() * 20;
const out = new Uint32Array(n);
const count = thinRange(xyz, 0, n, 100, new VoxelSet(), out, 0);
assert.equal(count, 1, 'one 100 m voxel holds everything');
assert.deepEqual(thinToFit(xyz, n, n), { indices: null, voxel: 0, count: n });
const fit = thinToFit(xyz, n, 50000);
assert.ok(fit.count <= 50000 && fit.count > 5000 && fit.voxel > START_VOXEL, JSON.stringify({ count: fit.count, voxel: fit.voxel }));
for (let k = 1; k < fit.count; k++) assert.ok(fit.indices[k] > fit.indices[k - 1], 'kept indices ascend');
console.log(`voxel thinning OK: a wall seen 100 times keeps ${kept.join(' + ')} of ${wall.length * 2 * BLOCK_FRAMES} points; ` +
  `200k random points fit 50k at ${(fit.voxel * 100).toFixed(1)} cm`);
