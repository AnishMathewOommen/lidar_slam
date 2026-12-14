// Checks docs/demo/lod.js: while the view moves a large cloud draws an even every-s-th sample
// within the budget, kept up to date as points arrive; when it stops every point is drawn; the
// budget falls on slow frames and rises on fast ones within its limits.
//
//   node web/lod_check.mjs
import assert from 'node:assert/strict';
import {
  LOD_MIN_BUDGET, LOD_START_BUDGET, PointLod, adaptBudget, fillStrideIndex, strideFor,
} from '../docs/demo/lod.js';

assert.equal(strideFor(1000, 1000), 1);
assert.equal(strideFor(1001, 1000), 2);
assert.equal(strideFor(10_000_000, 1_500_000), 7);
const out = new Uint32Array(10);
assert.equal(fillStrideIndex(out, 0, 10, 3), 4);
assert.deepEqual([...out.subarray(0, 4)], [0, 3, 6, 9]);
assert.equal(fillStrideIndex(out, 4, 16, 3), 6);
assert.deepEqual([...out.subarray(0, 6)], [0, 3, 6, 9, 12, 15]);

// Budget: slow frames lower it (from what was drawn), fast frames raise it, within the limits.
assert.equal(adaptBudget(1_000_000, 60, 1_000_000, 3_000_000), 800_000);
assert.equal(adaptBudget(1_000_000, 60, 500_000, 3_000_000), 400_000);
assert.equal(adaptBudget(1_000_000, 10, 1_000_000, 3_000_000), 1_100_000);
assert.equal(adaptBudget(1_000_000, 30, 1_000_000, 3_000_000), 1_000_000);
assert.equal(adaptBudget(LOD_MIN_BUDGET, 500, LOD_MIN_BUDGET, 3_000_000), LOD_MIN_BUDGET);
assert.equal(adaptBudget(2_900_000, 10, 2_900_000, 3_000_000), 3_000_000);

// A stand-in for THREE.BufferGeometry / BufferAttribute.
class Attr {
  constructor(array) { this.array = array; this.ranges = []; this.needsUpdate = false; }
  clearUpdateRanges() { this.ranges = []; }
  addUpdateRange(start, count) { this.ranges.push([start, count]); }
}
const geometry = {
  index: null,
  drawRange: [0, 0],
  setIndex(i) { this.index = i; },
  setDrawRange(start, count) { this.drawRange = [start, count]; },
};
const max = 6_000_000;
const lod = new PointLod(geometry, max, (a) => new Attr(a));
assert.equal(lod.budget, LOD_START_BUDGET);

// Still view: everything, no index.
assert.equal(lod.frame(4_000_000, false, 0), 4_000_000);
assert.equal(geometry.index, null);
assert.deepEqual(geometry.drawRange, [0, 4_000_000]);

// Moving: every 3rd point (4M / 1.5M), uploaded once, at most the budget.
let drawn = lod.frame(4_000_000, true, 0);
assert.equal(lod.stride, 3);
assert.equal(drawn, Math.ceil(4_000_000 / 3));
assert.ok(drawn <= LOD_START_BUDGET);
assert.equal(geometry.index, lod.index);
assert.deepEqual(geometry.drawRange, [0, drawn]);
assert.deepEqual(lod.index.ranges, [[0, drawn]]);
assert.equal(lod.indexArray[drawn - 1], (drawn - 1) * 3);

// Points arrive while moving at a fine frame rate: only the new entries are uploaded.
lod.index.needsUpdate = false;
const before = drawn;
drawn = lod.frame(4_300_000, true, 30);
assert.equal(lod.stride, 3);
assert.equal(drawn, Math.ceil(4_300_000 / 3));
assert.deepEqual(lod.index.ranges, [[before, drawn - before]]);
assert.ok(lod.index.needsUpdate);

// Slow frames: the budget falls and the stride grows; the index is rebuilt for it.
for (let k = 0; k < 6; k++) drawn = lod.frame(4_300_000, true, 80);
assert.ok(lod.budget < 600_000, `budget ${lod.budget}`);
assert.ok(drawn <= lod.budget && lod.stride >= 8, `drawn ${drawn}, stride ${lod.stride}`);
for (let i = 1; i < drawn; i++) assert.equal(lod.indexArray[i] - lod.indexArray[i - 1], lod.stride);

// Fast frames: it recovers.
for (let k = 0; k < 40; k++) lod.frame(4_300_000, true, 8);
assert.ok(lod.budget > 2_000_000, `budget ${lod.budget}`);

// Stopping draws everything again; a small cloud is never thinned.
assert.equal(lod.frame(4_300_000, false, 0), 4_300_000);
assert.equal(geometry.index, null);
assert.equal(lod.frame(200_000, true, 80), 200_000);
assert.equal(geometry.index, null);
console.log('LOD OK');
