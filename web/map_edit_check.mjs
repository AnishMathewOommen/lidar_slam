// Checks the page's map editing (docs/demo/map_edit.js): the box selection picks exactly the points
// whose projection lies in the box and never one behind the camera; deleting keeps every other
// point, in order, in every array; replaying the edits on a full copy (applyEdits) leaves the same
// points as editing it step by step; undo puts the arrays back byte for byte, also after several
// deletions undone in reverse order; and frame offsets move past a deletion as counted by hand.
//
//   node web/map_edit_check.mjs
import {
  applyEdits, complementIndices, measure, pickPoint, remapOffsets, removeIndices, restoreIndices, selectInRect, selectOutsideHeight,
} from '../docs/demo/map_edit.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };
let seed = 12345;
const rand = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);

const N = 20000;
const CAP = N + 10;
const positions = new Float32Array(CAP * 3);
const raw = new Float32Array(CAP * 3);
const colors = new Float32Array(CAP * 3);
const submap = new Int32Array(CAP);
for (let i = 0; i < N; i++) {
  for (let k = 0; k < 3; k++) {
    positions[i * 3 + k] = rand() * 4 - 2;
    raw[i * 3 + k] = rand() * 100;
    colors[i * 3 + k] = rand();
  }
  submap[i] = Math.floor(rand() * 50) - 1;
}
const arrays = () => [
  { array: raw, width: 3 }, { array: positions, width: 3 }, { array: colors, width: 3 }, { array: submap, width: 1 },
];
const snapshot = () => [raw, positions, colors, submap].map((a) => a.slice());
const same = (a, b, n) => {
  const x = new Uint8Array(a.buffer, a.byteOffset, n * a.BYTES_PER_ELEMENT);
  const y = new Uint8Array(b.buffer, b.byteOffset, n * b.BYTES_PER_ELEMENT);
  for (let i = 0; i < x.length; i++) if (x[i] !== y[i]) return false;
  return true;
};

// 1. Selection with the identity matrix: clip = world, w = 1.
const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const rect = { x0: 0.5, y0: 0.9, x1: -0.3, y1: -0.2 };  // corners in any order
const picked = selectInRect(positions, N, I, rect);
const expected = [];
for (let i = 0; i < N; i++) {
  const x = positions[i * 3], y = positions[i * 3 + 1];
  if (x >= -0.3 && x <= 0.5 && y >= -0.2 && y <= 0.9) expected.push(i);
}
check(picked.length === expected.length && expected.every((v, k) => picked[k] === v),
  `identity selection: ${picked.length} points, expected ${expected.length}`);

// 2. A perspective-like matrix (w = -z): points with z >= 0 are behind the camera, never selected.
const P = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -1, 0, 0, 0, 0];
const everything = selectInRect(positions, N, P, { x0: -1e9, y0: -1e9, x1: 1e9, y1: 1e9 });
let front = 0;
for (let i = 0; i < N; i++) if (positions[i * 3 + 2] < 0) front++;
check(everything.length === front, `behind-camera points: selected ${everything.length}, in front ${front}`);
check(everything.every((i) => positions[i * 3 + 2] < 0), 'a point behind the camera was selected');

// 3. Delete, check the survivors, undo, compare bytes. Then three deletions undone in reverse.
const original = snapshot();
const del = removeIndices(arrays(), N, picked);
check(del.count === N - picked.length, `count after deletion: ${del.count}`);
{
  const gone = new Set(picked);
  let k = 0;
  let ok = true;
  for (let i = 0; i < N && ok; i++) {
    if (gone.has(i)) continue;
    for (const [a, w] of [[0, 3], [1, 3], [2, 3], [3, 1]]) {
      const arr = [raw, positions, colors, submap][a];
      for (let c = 0; c < w; c++) if (!Object.is(arr[k * w + c], original[a][i * w + c])) ok = false;
    }
    k++;
  }
  check(ok, 'surviving points changed or reordered');
}
let count = restoreIndices(arrays(), del.count, del.removed);
check(count === N, `count after undo: ${count}`);
original.forEach((a, k) => check(same(a, [raw, positions, colors, submap][k], N * (k === 3 ? 1 : 3)), `undo: array ${k} differs`));

const history = [];
count = N;
for (const r of [{ x0: -2, y0: -2, x1: 0, y1: 0 }, { x0: -1, y0: -1, x1: 1, y1: 1 }, { x0: 1.5, y0: -2, x1: 2, y1: 2 }]) {
  const idx = selectInRect(positions, count, I, r);
  const res = removeIndices(arrays(), count, idx);
  history.push(res.removed);
  count = res.count;
}
check(count < N / 2, `three deletions left ${count} points`);
while (history.length) count = restoreIndices(arrays(), count, history.pop());
check(count === N, `count after three undos: ${count}`);
original.forEach((a, k) => check(same(a, [raw, positions, colors, submap][k], N * (k === 3 ? 1 : 3)), `three undos: array ${k} differs`));

// 4. Frame offsets: each loses the deleted indices below it.
const offsets = new Int32Array([0, 10, 10, 250, 4000, 9999, 15000, N]);
const want = Array.from(offsets, (o) => o - picked.filter((i) => i < o).length);
remapOffsets(offsets, offsets.length, picked);
check(want.every((v, k) => offsets[k] === v), `offsets ${Array.from(offsets)} expected ${want}`);

// 5. Keeping a box: the complement of its points, and with them every point exactly once.
{
  const inside = selectInRect(positions, N, I, rect);
  const outside = complementIndices(inside, N);
  const seen = new Uint8Array(N);
  for (const i of inside) seen[i]++;
  for (const i of outside) seen[i]++;
  check(seen.every((v) => v === 1), 'box and its complement do not cover every point once');
  check(outside.every((v, k) => k === 0 || outside[k - 1] < v), 'complement not ascending');
  check(complementIndices(new Uint32Array(0), 5).join() === '0,1,2,3,4', 'complement of nothing');
}

// 6. Height range: exactly the points outside it, by hand.
{
  const out = selectOutsideHeight(positions, N, -0.5, 0.7);
  const want = [];
  for (let i = 0; i < N; i++) if (positions[i * 3 + 2] < -0.5 || positions[i * 3 + 2] > 0.7) want.push(i);
  check(out.length === want.length && want.every((v, k) => out[k] === v), `height: ${out.length} outside, expected ${want.length}`);
}

// 7. Picking: with the identity matrix, among points within the radius the one with the smallest
// w (here w = 1 for all, so the first); with the perspective-like P, the nearest to the camera.
{
  const pts = Float32Array.from([0, 0, -5, 0.01, 0, -2, 0.5, 0.5, -1, 0, 0, 3]);  // the last is behind the camera
  const got = pickPoint(pts, 4, P, 0, 0, 0.02, 0.02);
  check(got === 1, `pick nearest under the pointer: ${got}, expected 1`);
  check(pickPoint(pts, 4, P, 0.9, 0.9, 0.02, 0.02) === -1, 'pick where there is no point');
  // P projects (x, y, z) to (x / -z, y / -z): point 2 is at (0.5, 0.5).
  check(pickPoint(pts, 4, P, 0.5, 0.5, 0.02, 0.02) === 2, 'pick an off-centre point');
}

// 8. Measuring: a 3-4-5 triangle in the ground plane, then a rise.
{
  const m = measure([[0, 0, 0], [3, 0, 0], [3, 4, 0]]);
  check(Math.abs(m.total - 7) < 1e-12 && m.segments.length === 2, `measure total ${m.total}`);
  check(Math.abs(m.area - 6) < 1e-12, `measure area ${m.area}`);
  const up = measure([[0, 0, 1], [0, 3, 5]]);
  check(Math.abs(up.total - 5) < 1e-12 && up.rise === 4 && up.area === null, 'measure a rise');
  check(measure([[1, 2, 3]]).total === 0, 'one point measures 0');
}

// 9. Nothing selected: nothing changes.
const none = removeIndices(arrays(), N, new Uint32Array(0));
check(none.count === N, 'empty deletion changed the count');

// 7. Edits replayed on another copy of the map: the same points, in order, as deleting step by
// step with the page's own selections (a box, a height cut, keeping a box).
{
  const full = positions.slice(0, N * 3);
  const ops = [
    { type: 'rect', m: I, rect: { x0: -0.5, y0: -0.5, x1: 0.3, y1: 0.4 }, keep: false },
    { type: 'height', lo: -1.5, hi: 1.2 },
    { type: 'rect', m: I, rect: { x0: -1.2, y0: -1.0, x1: 1.1, y1: 0.9 }, keep: true },
  ];
  let cur = full.slice();
  let count = N;
  for (const op of ops) {
    let idx = op.type === 'height' ? selectOutsideHeight(cur, count, op.lo, op.hi) : selectInRect(cur, count, op.m, op.rect);
    if (op.keep) idx = complementIndices(idx, count);
    count = removeIndices([{ array: cur, width: 3 }], count, idx).count;
  }
  const replayed = applyEdits(full, N, ops);
  check(replayed.length === count * 3 && replayed.every((v, k) => v === cur[k]),
    `applyEdits left ${replayed.length / 3} points, step by step ${count}`);
  check(count > 0 && count < N, `edit replay test removed ${N - count} of ${N}`);
}

if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log(`map editing: ${picked.length} of ${N} points selected and deleted, undo exact, offsets moved; keep, height, pick, measure`);
