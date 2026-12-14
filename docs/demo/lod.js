// Level of detail for the point cloud view: while the view moves (dragging, zooming, following
// the sensor), draw every s-th point so that at most `budget` points are drawn; when it stops,
// draw them all again. The points arrive scan after scan, so every s-th point is an even sample of
// the whole map. The budget follows the frame time while moving: a slow frame lowers it, a fast
// one raises it, so a phone and a desktop GPU each get what they can draw smoothly.

export const LOD_MIN_BUDGET = 250_000;
export const LOD_START_BUDGET = 1_500_000;
export const LOD_SLOW_MS = 40; // below 25 frames per second
export const LOD_FAST_MS = 22; // the display's refresh, with some slack
export const LOD_IDLE_MS = 250; // the view has stopped moving this long ago: draw everything

// The stride for drawing at most `budget` of `n` points (1: all).
export function strideFor(n, budget) {
  return n <= budget ? 1 : Math.ceil(n / budget);
}

// Writes 0, s, 2s, ... below n into `out` from the entry `from` on and returns their count.
export function fillStrideIndex(out, from, n, stride) {
  let k = from;
  for (let i = from * stride; i < n && k < out.length; i += stride) out[k++] = i;
  return k;
}

// The next budget from the time the last frame took to draw `drawn` points.
export function adaptBudget(budget, frameMs, drawn, max) {
  let next = budget;
  if (frameMs > LOD_SLOW_MS) next = Math.min(budget, drawn) * 0.8;
  else if (frameMs < LOD_FAST_MS) next = budget * 1.1;
  return Math.round(Math.min(Math.max(next, LOD_MIN_BUDGET), Math.max(max, LOD_MIN_BUDGET)));
}

// Keeps a THREE.Points geometry's index and draw range. `makeIndex(array)` returns the index
// attribute for `array` (THREE.BufferAttribute), so this module needs no three.js itself.
export class PointLod {
  constructor(geometry, maxPoints, makeIndex) {
    this.geometry = geometry;
    this.indexArray = new Uint32Array(maxPoints);
    this.index = makeIndex(this.indexArray);
    this.budget = LOD_START_BUDGET;
    this.maxPoints = maxPoints;
    this.stride = 0;
    this.filled = 0; // entries of the index that hold every stride-th point
    this.drawn = 0;
    this.reduced = false;
  }

  // Before drawing a frame of `count` points. `moving`: the view moved within LOD_IDLE_MS;
  // `frameMs`: how long the previous frame took (0 when unknown).
  frame(count, moving, frameMs) {
    if (moving && frameMs > 0) this.budget = adaptBudget(this.budget, frameMs, this.drawn || count, this.maxPoints);
    const stride = moving ? strideFor(count, this.budget) : 1;
    if (stride === 1) return this.all(count);
    if (stride !== this.stride || (this.filled > 0 && (this.filled - 1) * stride >= count)) {
      this.stride = stride;
      this.filled = 0;
    }
    const before = this.filled;
    this.filled = fillStrideIndex(this.indexArray, this.filled, count, stride);
    if (this.filled > before) {
      this.index.clearUpdateRanges();
      this.index.addUpdateRange(before, this.filled - before);
      this.index.needsUpdate = true;
    }
    if (this.geometry.index !== this.index) this.geometry.setIndex(this.index);
    this.geometry.setDrawRange(0, this.filled);
    this.drawn = this.filled;
    this.reduced = true;
    return this.filled;
  }

  // Draw every point (also before a capture that must show the whole map).
  all(count) {
    if (this.geometry.index) this.geometry.setIndex(null);
    this.geometry.setDrawRange(0, count);
    this.drawn = count;
    this.reduced = false;
    return count;
  }

  // The points changed place or were replaced: the index is still valid, only its count may not be.
  reset() {
    this.stride = 0;
    this.filled = 0;
  }
}
