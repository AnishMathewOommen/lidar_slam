// Editing the finished map in the page: the points inside a box drawn on the screen are deleted
// (or all but them are), so are the points above or below a height range, and each deletion can be
// undone. Also picking a point under the pointer and measuring through picked points. The page keeps its map in flat typed arrays (positions as
// drawn, odometry-frame positions, colours, submap ids), and the download saves the points as
// drawn, so deleting from those arrays removes the points from the saved map too.
// No three.js here, so web/map_edit_check.mjs runs it in Node.
import { voxelKey } from './voxel_thin.js';

// Indices (ascending) of the points whose projection falls inside `rect`.
// positions: x y z per point; m: the 4x4 world -> clip matrix, column-major (three.js
// Matrix4.elements: projection x view x the map group's world matrix); rect: { x0, y0, x1, y1 }
// in normalized device coordinates (-1..1, y up). Points behind the camera are never selected.
export function selectInRect(positions, count, m, rect) {
  const x0 = Math.min(rect.x0, rect.x1), x1 = Math.max(rect.x0, rect.x1);
  const y0 = Math.min(rect.y0, rect.y1), y1 = Math.max(rect.y0, rect.y1);
  const out = new Uint32Array(count);
  let n = 0;
  for (let i = 0; i < count; i++) {
    const x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2];
    const w = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (!(w > 0)) continue;
    const u = (m[0] * x + m[4] * y + m[8] * z + m[12]) / w;
    if (u < x0 || u > x1) continue;
    const v = (m[1] * x + m[5] * y + m[9] * z + m[13]) / w;
    if (v < y0 || v > y1) continue;
    out[n++] = i;
  }
  return out.slice(0, n);
}

// Deletes the points `indices` (ascending, unique, below count) from every array of `arrays`
// ({ array, width }: width values per point), keeping the others in their order.
// Returns the new count and what undo needs: the indices and each array's deleted values.
export function removeIndices(arrays, count, indices) {
  const saved = arrays.map(({ array, width }) => new array.constructor(indices.length * width));
  for (let k = 0; k < indices.length; k++) {
    const i = indices[k];
    arrays.forEach(({ array, width }, a) => saved[a].set(array.subarray(i * width, i * width + width), k * width));
  }
  let kept = 0;
  let k = 0;
  for (let i = 0; i < count; i++) {
    if (k < indices.length && indices[k] === i) { k++; continue; }
    if (kept !== i) {
      for (const { array, width } of arrays) array.copyWithin(kept * width, i * width, i * width + width);
    }
    kept++;
  }
  return { count: kept, removed: { indices: Uint32Array.from(indices), saved } };
}

// Undoes removeIndices: puts the deleted points back where they were. Returns the new count.
// The arrays must have room for count + removed.indices.length points.
export function restoreIndices(arrays, count, removed) {
  const { indices, saved } = removed;
  let kept = count - 1;
  let k = indices.length - 1;
  // From the end backwards: every write lands at or after the point it reads, so nothing is
  // overwritten before it is moved.
  for (let dst = count + indices.length - 1; dst >= 0; dst--) {
    if (k >= 0 && indices[k] === dst) {
      arrays.forEach(({ array, width }, a) => array.set(saved[a].subarray(k * width, k * width + width), dst * width));
      k--;
    } else {
      if (kept !== dst) {
        for (const { array, width } of arrays) array.copyWithin(dst * width, kept * width, kept * width + width);
      }
      kept--;
    }
  }
  return count + indices.length;
}

// Moves point offsets (such as the first point of each odometry frame) past a deletion: each
// offset loses the number of deleted indices below it. offsets[0 .. length) is changed in place.
export function remapOffsets(offsets, length, indices) {
  for (let f = 0; f < length; f++) {
    const o = offsets[f];
    let lo = 0, hi = indices.length;  // count of indices < o
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (indices[mid] < o) lo = mid + 1; else hi = mid;
    }
    offsets[f] = o - lo;
  }
}

// The indices below count that are not in `indices` (ascending, unique): for keeping only the points
// inside a box, delete its complement.
export function complementIndices(indices, count) {
  const out = new Uint32Array(count - indices.length);
  let n = 0;
  let k = 0;
  for (let i = 0; i < count; i++) {
    if (k < indices.length && indices[k] === i) { k++; continue; }
    out[n++] = i;
  }
  return out;
}

// Indices (ascending) of the points whose height (z) lies outside [zMin, zMax].
export function selectOutsideHeight(positions, count, zMin, zMax) {
  const out = new Uint32Array(count);
  let n = 0;
  for (let i = 0; i < count; i++) {
    const z = positions[i * 3 + 2];
    if (z < zMin || z > zMax) out[n++] = i;
  }
  return out.slice(0, n);
}

// The point a click at (x, y) (normalized device coordinates) lands on: of the points whose
// projection lies within rx, ry of it (an ellipse, a few pixels), the one nearest the camera.
// m as for selectInRect. Returns -1 when no point is that close.
export function pickPoint(positions, count, m, x, y, rx, ry) {
  let best = -1;
  let bestW = Infinity;
  for (let i = 0; i < count; i++) {
    const px = positions[i * 3], py = positions[i * 3 + 1], pz = positions[i * 3 + 2];
    const w = m[3] * px + m[7] * py + m[11] * pz + m[15];
    if (!(w > 0) || w >= bestW) continue;
    const du = ((m[0] * px + m[4] * py + m[8] * pz + m[12]) / w - x) / rx;
    if (du > 1 || du < -1) continue;
    const dv = ((m[1] * px + m[5] * py + m[9] * pz + m[13]) / w - y) / ry;
    if (du * du + dv * dv > 1) continue;
    best = i;
    bestW = w;
  }
  return best;
}

// A measurement through points [[x, y, z], ...] (metres): each segment's length, the total, the
// height from the first point to the last, and, from three points on, the area the points enclose
// seen from above (the polygon closed back to the first point, projected on the ground).
export function measure(points) {
  const segments = [];
  for (let k = 1; k < points.length; k++) {
    const [a, b] = [points[k - 1], points[k]];
    segments.push(Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]));
  }
  let area = null;
  if (points.length >= 3) {
    let twice = 0;
    for (let k = 0; k < points.length; k++) {
      const [a, b] = [points[k], points[(k + 1) % points.length]];
      twice += a[0] * b[1] - b[0] * a[1];
    }
    area = Math.abs(twice) / 2;
  }
  return {
    segments, total: segments.reduce((s, v) => s + v, 0),
    rise: points.length >= 2 ? points[points.length - 1][2] - points[0][2] : 0, area,
  };
}

// The page's deletions replayed on another copy of the map: an opened map larger than the page holds
// is shown and edited thinned, and its edits are applied to every point of the file when it is
// saved. ops, in order: { type: 'rect', m, rect, keep } (a box as selectInRect takes it; keep deletes
// everything outside it instead), { type: 'height', lo, hi } (deletes below lo and above hi) or
// { type: 'voxels', voxel, keys } (deletes the points in the voxels of size `voxel` whose voxelKey is
// in `keys`: points the page picked, such as stray points, each standing for its voxel of the file).
// Returns the points left (Float32Array, x y z).
export function applyEdits(positions, count, ops) {
  const alive = new Uint8Array(count).fill(1);
  for (const op of ops) {
    if (op.type === 'voxels') {
      const keys = new Set(op.keys), inv = 1 / op.voxel;
      for (let i = 0; i < count; i++) {
        if (alive[i] && keys.has(voxelKey(positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2], inv))) alive[i] = 0;
      }
      continue;
    }
    if (op.type === 'height') {
      for (let i = 0; i < count; i++) {
        const z = positions[i * 3 + 2];
        if (z < op.lo || z > op.hi) alive[i] = 0;
      }
      continue;
    }
    const m = op.m;
    const x0 = Math.min(op.rect.x0, op.rect.x1), x1 = Math.max(op.rect.x0, op.rect.x1);
    const y0 = Math.min(op.rect.y0, op.rect.y1), y1 = Math.max(op.rect.y0, op.rect.y1);
    for (let i = 0; i < count; i++) {
      if (!alive[i]) continue;
      const x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2];
      const w = m[3] * x + m[7] * y + m[11] * z + m[15];
      let inside = w > 0;
      if (inside) {
        const u = (m[0] * x + m[4] * y + m[8] * z + m[12]) / w;
        const v = (m[1] * x + m[5] * y + m[9] * z + m[13]) / w;
        inside = u >= x0 && u <= x1 && v >= y0 && v <= y1;
      }
      if (inside !== Boolean(op.keep)) alive[i] = 0;
    }
  }
  let n = 0;
  for (let i = 0; i < count; i++) n += alive[i];
  const out = new Float32Array(n * 3);
  for (let i = 0, k = 0; i < count; i++) {
    if (!alive[i]) continue;
    out[k++] = positions[i * 3];
    out[k++] = positions[i * 3 + 1];
    out[k++] = positions[i * 3 + 2];
  }
  return out;
}
