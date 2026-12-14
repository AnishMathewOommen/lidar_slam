// A 2-D plan of the map's walls: building facades outdoors, room walls indoors, as SVG (to look at)
// or DXF (for CAD). Whatever stands from 1.5 m to 3.5 m above the local ground is a wall candidate;
// candidates that line up over at least `minLength` become walls, so parked cars and hedges (too
// low), tree crowns (not a line) and poles (too short) drop out. Pure JavaScript, no three.js:
// web/site_plan_check.mjs runs it in Node.
//
// 1. Ground: the `groundQuantile` height of each `groundCell` square; a square far above its
//    neighbours (a roof, a canopy) takes theirs, and holes are filled from their neighbours.
// 2. Wall cells: `cell` squares that hold points in every height band above the ground.
// 3. Cells whose neighbourhood (within `neighbourRadius`) is not a line are dropped.
// 4. Lines, strongest first (a Hough transform): the cells near the best line are fitted, the fit
//    is cut where it has gaps longer than `maxGap`, and each piece long, thin, filled and
//    uncrowded enough becomes a wall and takes its cells away. Collinear walls then merge.
// 5. Walls within `snapDeg` of the plan's main direction (or square to it) are turned onto it,
//    and wall ends within `cornerGap` of a corner with another wall are moved onto the corner.
// The result depends only on the points, not on their order.

export const SITE_PLAN_DEFAULTS = {
  groundCell: 2.0,          // m
  groundQuantile: 0.05,
  cell: 0.2,                // m, wall grid
  bands: [1.5, 2.5],        // band k covers [bands[k], bands[k] + bandHeight) above the ground:
  bandHeight: 1.0,          // above parked cars and hedges
  minBandPoints: 1,
  neighbourRadius: 1.0,     // m, a wall cell's neighbourhood...
  minLinearity: 0.6,        // ...must be this much a line (1 - minor / major eigenvalue)
  inlierBand: 0.25,         // m, cells this close to a line belong to it
  sideBand: 0.8,            // m, cells this close to a wall but not on it...
  maxSideRatio: 1.0,        // ...may be at most this many per wall cell (a tree crown has more)
  maxRms: 0.15,             // m, a segment's spread across its line
  minFill: 0.5,             // fraction of a segment's length its cells cover
  maxGap: 1.5,              // m
  minLength: 4.0,           // m
  mergeAngleDeg: 4,
  mergeOffset: 0.3,         // m
  mergeGap: 1.5,            // m
  snapDeg: 6,
  cornerGap: 1.0,           // m, wall ends this close to where two walls would meet are joined there
  minCornerDeg: 30,
  heightBand: 0.3,          // m, points this close to a wall give its height...
  heightQuantile: 0.98,     // ...this quantile of their heights above the ground
};

const key = (i, j) => i * 1048576 + j;  // i, j within ±524288 cells

// The `q` quantile of a small array (sorted in place).
function quantile(values, q) {
  values.sort((a, b) => a - b);
  return values[Math.min(values.length - 1, Math.floor(q * values.length))];
}

// Ground height per groundCell: returns z(x, y).
export function groundModel(points, count, o) {
  const cells = new Map();
  let minI = Infinity, maxI = -Infinity, minJ = Infinity, maxJ = -Infinity;
  for (let p = 0; p < count; p++) {
    if (!Number.isFinite(points[3 * p]) || !Number.isFinite(points[3 * p + 1]) || !Number.isFinite(points[3 * p + 2])) continue;
    const i = Math.floor(points[3 * p] / o.groundCell), j = Math.floor(points[3 * p + 1] / o.groundCell);
    const k = key(i, j);
    let list = cells.get(k);
    if (!list) { list = []; cells.set(k, list); }
    list.push(points[3 * p + 2]);
    if (i < minI) minI = i; if (i > maxI) maxI = i; if (j < minJ) minJ = j; if (j > maxJ) maxJ = j;
  }
  if (!cells.size) return () => NaN;
  const w = maxI - minI + 1, h = maxJ - minJ + 1;
  const z = new Float64Array(w * h).fill(NaN);
  for (const [k, list] of cells) {
    if (list.length < 5) continue;
    const i = Math.round(k / 1048576), j = k - i * 1048576;
    z[(i - minI) * h + (j - minJ)] = quantile(list, o.groundQuantile);
  }
  // A cell whose ground sits well above its neighbours' lowest is a roof or a canopy seen from
  // below only: take the neighbourhood's minimum instead (twice, for wider ones).
  for (let pass = 0; pass < 2; pass++) {
    const next = z.slice();
    for (let i = 0; i < w; i++) for (let j = 0; j < h; j++) {
      const v = z[i * h + j];
      if (Number.isNaN(v)) continue;
      let low = v;
      for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
        const a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= w || b >= h) continue;
        const u = z[a * h + b];
        if (u < low) low = u;
      }
      if (v - low > 2.0) next[i * h + j] = low + 0.5 * o.groundCell;
    }
    z.set(next);
  }
  // Holes take the mean of their known neighbours, ring by ring.
  for (let filled = true; filled;) {
    filled = false;
    const next = z.slice();
    for (let i = 0; i < w; i++) for (let j = 0; j < h; j++) {
      if (!Number.isNaN(z[i * h + j])) continue;
      let sum = 0, n = 0;
      for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
        const a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= w || b >= h) continue;
        const u = z[a * h + b];
        if (!Number.isNaN(u)) { sum += u; n++; }
      }
      if (n) { next[i * h + j] = sum / n; filled = true; }
    }
    z.set(next);
  }
  return (x, y) => {
    const i = Math.min(w - 1, Math.max(0, Math.floor(x / o.groundCell) - minI));
    const j = Math.min(h - 1, Math.max(0, Math.floor(y / o.groundCell) - minJ));
    return z[i * h + j];
  };
}

// Cells (x, y centres) that hold points in every height band.
export function wallCells(points, count, ground, o) {
  const bands = new Map();
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1];
    const above = points[3 * p + 2] - ground(x, y);
    let band = -1;
    for (let b = 0; b < o.bands.length; b++) {
      if (above >= o.bands[b] && above < o.bands[b] + o.bandHeight) band = b;
    }
    if (band < 0) continue;
    const k = key(Math.floor(x / o.cell), Math.floor(y / o.cell));
    let c = bands.get(k);
    if (!c) { c = new Int32Array(o.bands.length); bands.set(k, c); }
    c[band]++;
  }
  const keys = [];
  for (const [k, c] of bands) if (c.every(n => n >= o.minBandPoints)) keys.push(k);
  keys.sort((a, b) => a - b);
  const xy = new Float64Array(2 * keys.length);
  keys.forEach((k, n) => {
    const i = Math.round(k / 1048576), j = k - i * 1048576;
    xy[2 * n] = (i + 0.5) * o.cell; xy[2 * n + 1] = (j + 0.5) * o.cell;
  });
  return xy;
}

// Calls fn(index) for every cell within `radius` of (x, y).
function makeNear(xy, radius) {
  const grid = new Map();
  for (let n = 0; n < xy.length / 2; n++) {
    const k = key(Math.floor(xy[2 * n] / radius), Math.floor(xy[2 * n + 1] / radius));
    let list = grid.get(k);
    if (!list) { list = []; grid.set(k, list); }
    list.push(n);
  }
  return (x, y, fn) => {
    const i = Math.floor(x / radius), j = Math.floor(y / radius);
    for (let a = i - 1; a <= i + 1; a++) for (let b = j - 1; b <= j + 1; b++) {
      const list = grid.get(key(a, b));
      if (!list) continue;
      for (const n of list) {
        const dx = xy[2 * n] - x, dy = xy[2 * n + 1] - y;
        if (dx * dx + dy * dy <= radius * radius) fn(n);
      }
    }
  };
}

// Principal direction (radians, [0, pi)) and linearity of 2-D points given by their sums.
function principal(n, sx, sy, sxx, syy, sxy) {
  const mx = sx / n, my = sy / n;
  const cxx = sxx / n - mx * mx, cyy = syy / n - my * my, cxy = sxy / n - mx * my;
  const tr = cxx + cyy, det = cxx * cyy - cxy * cxy;
  const disc = Math.sqrt(Math.max(0, tr * tr / 4 - det));
  const major = tr / 2 + disc, minor = tr / 2 - disc;
  let angle = 0.5 * Math.atan2(2 * cxy, cxx - cyy);
  if (angle < 0) angle += Math.PI;
  return { angle, linearity: major > 0 ? 1 - minor / major : 0, mx, my };
}

const angleDiff = (a, b) => {
  const d = Math.abs(a - b) % Math.PI;
  return Math.min(d, Math.PI - d);
};

// A binary max-heap of (votes, k), ordered by votes and then by smaller k.
class MaxHeap {
  constructor() { this.v = []; this.k = []; }
  before(i, j) { return this.v[i] > this.v[j] || (this.v[i] === this.v[j] && this.k[i] < this.k[j]); }
  swap(i, j) {
    [this.v[i], this.v[j]] = [this.v[j], this.v[i]];
    [this.k[i], this.k[j]] = [this.k[j], this.k[i]];
  }
  push(votes, k) {
    this.v.push(votes); this.k.push(k);
    for (let i = this.v.length - 1; i > 0;) {
      const parent = (i - 1) >> 1;
      if (!this.before(i, parent)) break;
      this.swap(i, parent); i = parent;
    }
  }
  pop() {
    if (!this.v.length) return null;
    const top = { votes: this.v[0], k: this.k[0] };
    const lastV = this.v.pop(), lastK = this.k.pop();
    if (this.v.length) {
      this.v[0] = lastV; this.k[0] = lastK;
      for (let i = 0; ;) {
        const l = 2 * i + 1, r = l + 1;
        let m = i;
        if (l < this.v.length && this.before(l, m)) m = l;
        if (r < this.v.length && this.before(r, m)) m = r;
        if (m === i) break;
        this.swap(i, m); i = m;
      }
    }
    return top;
  }
}

// The cells whose neighbourhood (within neighbourRadius) is a line, not a blob like a tree crown.
function linearCells(xy, o) {
  const near = makeNear(xy, o.neighbourRadius);
  const keep = [];
  for (let n = 0; n < xy.length / 2; n++) {
    let m = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    near(xy[2 * n], xy[2 * n + 1], (q) => {
      const x = xy[2 * q], y = xy[2 * q + 1];
      m++; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
    });
    if (m >= 3 && principal(m, sx, sy, sxx, syy, sxy).linearity >= o.minLinearity) keep.push(xy[2 * n], xy[2 * n + 1]);
  }
  return Float64Array.from(keep);
}

// Wall segments [{x0, y0, x1, y1, length}] from wall cells: the strongest straight line of the
// remaining cells (Hough transform, 1 degree x one cell), refined by a fit to the cells near it and
// cut where it has gaps; its walls take their cells away, and the next line follows.
export function wallSegments(xyAll, o, stats = {}) {
  const xy = linearCells(xyAll, o);
  stats.linearCells = xy.length / 2;
  const count = xy.length / 2;
  if (!count) return [];
  let cx = 0, cy = 0;
  for (let n = 0; n < count; n++) { cx += xy[2 * n]; cy += xy[2 * n + 1]; }
  cx /= count; cy /= count;
  let reach = 0;
  for (let n = 0; n < count; n++) reach = Math.max(reach, Math.hypot(xy[2 * n] - cx, xy[2 * n + 1] - cy));
  const A = 180, R = 2 * Math.ceil(reach / o.cell) + 3, half = (R - 1) / 2;
  const cos = new Float64Array(A), sin = new Float64Array(A);
  for (let a = 0; a < A; a++) { cos[a] = Math.cos(a * Math.PI / A); sin[a] = Math.sin(a * Math.PI / A); }
  const acc = new Int32Array(A * R);
  const vote = (n, d) => {
    const x = xy[2 * n] - cx, y = xy[2 * n + 1] - cy;
    for (let a = 0; a < A; a++) acc[a * R + Math.round((x * cos[a] + y * sin[a]) / o.cell + half)] += d;
  };
  for (let n = 0; n < count; n++) vote(n, 1);
  // Per angle, the cells by rho bin (a counting sort), so a line's cells are found without a scan.
  const offsets = new Int32Array(A * (R + 1)), items = new Int32Array(A * count);
  for (let a = 0; a < A; a++) {
    const base = a * (R + 1), bins = new Int32Array(count);
    for (let n = 0; n < count; n++) {
      bins[n] = Math.round(((xy[2 * n] - cx) * cos[a] + (xy[2 * n + 1] - cy) * sin[a]) / o.cell + half);
      offsets[base + bins[n] + 1]++;
    }
    for (let r = 0; r < R; r++) offsets[base + r + 1] += offsets[base + r];
    const fillAt = offsets.slice(base, base + R);
    for (let n = 0; n < count; n++) items[a * count + fillAt[bins[n]]++] = n;
  }
  // Calls fn(n) for the cells in rho bins [r0, r1] at angle a (in index order within each bin).
  const cellsNear = (a, r0, r1, fn) => {
    const base = a * (R + 1);
    for (let r = Math.max(0, r0); r <= Math.min(R - 1, r1); r++) {
      for (let k = offsets[base + r]; k < offsets[base + r + 1]; k++) fn(items[a * count + k]);
    }
  };
  const alive = new Uint8Array(count).fill(1);
  const near = makeNear(xy, o.sideBand);
  const minVotes = Math.ceil(0.5 * o.minLength / o.cell);
  const segments = [];
  stats.lines = 0;
  // Bins by votes, highest first (ties: lowest bin); an entry whose bin has lost votes since it
  // was pushed goes back with its current count.
  const heap = new MaxHeap();
  for (let k = 0; k < acc.length; k++) if (acc[k] >= minVotes) heap.push(acc[k], k);
  for (;;) {
    const top = heap.pop();
    if (!top) break;
    const best = top.k;
    if (acc[best] !== top.votes) {
      if (acc[best] >= minVotes) heap.push(acc[best], best);
      continue;
    }
    const a0 = Math.floor(best / R), r0 = best % R;
    // The cells of the Hough line's bin and its two neighbours, then the fitted line through them.
    let m = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    cellsNear(a0, r0 - 1, r0 + 1, (n) => {
      if (!alive[n]) return;
      const x = xy[2 * n] - cx, y = xy[2 * n + 1] - cy;
      m++; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
    });
    const pc = m >= 2 ? principal(m, sx, sy, sxx, syy, sxy)
      : { angle: a0 * Math.PI / A + Math.PI / 2, mx: 0, my: 0 };
    const ux = Math.cos(pc.angle), uy = Math.sin(pc.angle);
    // The fitted line's own bin (its normal's angle), widened by a metre for the angle's rounding.
    let normal = pc.angle + Math.PI / 2;
    while (normal >= Math.PI) normal -= Math.PI;
    let a1 = Math.round(normal * A / Math.PI), sign = 1;
    if (a1 === A) { a1 = 0; sign = -1; }
    const rho1 = sign * (pc.mx * Math.cos(normal) + pc.my * Math.sin(normal)) / o.cell + half;
    const widen = Math.ceil((o.inlierBand + 1.0) / o.cell);
    const along = [];
    cellsNear(a1, Math.floor(rho1) - widen, Math.ceil(rho1) + widen, (n) => {
      if (!alive[n]) return;
      const x = xy[2 * n] - cx - pc.mx, y = xy[2 * n + 1] - cy - pc.my;
      const d = -x * uy + y * ux;
      if (Math.abs(d) <= o.inlierBand) along.push({ n, t: x * ux + y * uy, d });
    });
    along.sort((p, q) => p.t - q.t || p.n - q.n);
    let found = 0;
    for (let start = 0, k = 1; k <= along.length; k++) {
      if (k < along.length && along[k].t - along[k - 1].t <= o.maxGap) continue;
      const piece = along.slice(start, k);
      start = k;
      const length = piece.length ? piece[piece.length - 1].t - piece[0].t : 0;
      if (length < o.minLength) continue;
      const meanD = piece.reduce((s, p) => s + p.d, 0) / piece.length;
      const rms = Math.sqrt(piece.reduce((s, p) => s + (p.d - meanD) ** 2, 0) / piece.length);
      const fill = piece.length * o.cell / length;
      // Cells beside the line but not on it: a wall has few, a tree crown many.
      const own = new Set(piece.map(p => p.n));
      let side = 0;
      const sideSeen = new Set();
      for (const p of piece) {
        near(xy[2 * p.n], xy[2 * p.n + 1], (q) => {
          if (own.has(q) || sideSeen.has(q) || !alive[q]) return;
          sideSeen.add(q); side++;
        });
      }
      if (rms > o.maxRms) { stats.thick = (stats.thick || 0) + 1; continue; }
      if (fill < o.minFill) { stats.sparse = (stats.sparse || 0) + 1; continue; }
      if (side > o.maxSideRatio * piece.length) { stats.crowded = (stats.crowded || 0) + 1; continue; }
      const ox = cx + pc.mx - uy * meanD, oy = cy + pc.my + ux * meanD;
      segments.push({
        x0: ox + ux * piece[0].t, y0: oy + uy * piece[0].t,
        x1: ox + ux * piece[piece.length - 1].t, y1: oy + uy * piece[piece.length - 1].t,
        length, support: piece.length,
      });
      for (const p of piece) { alive[p.n] = 0; vote(p.n, -1); }
      found++;
    }
    stats.lines++;
    // A line that gave no wall cannot win again, nor can its neighbours in the accumulator.
    if (!found) {
      for (let da = -1; da <= 1; da++) for (let dr = -1; dr <= 1; dr++) {
        const a = (a0 + da + A) % A, r = r0 + dr;
        if (r >= 0 && r < R) acc[a * R + r] = -1;
      }
    }
  }
  return mergeSegments(segments, o);
}

const segAngle = s => {
  let a = Math.atan2(s.y1 - s.y0, s.x1 - s.x0);
  if (a < 0) a += Math.PI;
  if (a >= Math.PI) a -= Math.PI;
  return a;
};

// Joins collinear neighbours (repeatedly, longest first).
function mergeSegments(segments, o) {
  const tol = o.mergeAngleDeg * Math.PI / 180;
  let list = segments.slice().sort((a, b) => b.length - a.length || a.x0 - b.x0 || a.y0 - b.y0);
  for (let changed = true; changed;) {
    changed = false;
    outer: for (let a = 0; a < list.length; a++) {
      for (let b = a + 1; b < list.length; b++) {
        const s = list[a], t = list[b];
        if (angleDiff(segAngle(s), segAngle(t)) > tol) continue;
        const ux = (s.x1 - s.x0) / s.length, uy = (s.y1 - s.y0) / s.length;
        const off = p => Math.abs(-(p[0] - s.x0) * uy + (p[1] - s.y0) * ux);
        if (off([t.x0, t.y0]) > o.mergeOffset || off([t.x1, t.y1]) > o.mergeOffset) continue;
        const proj = p => (p[0] - s.x0) * ux + (p[1] - s.y0) * uy;
        const t0 = proj([t.x0, t.y0]), t1 = proj([t.x1, t.y1]);
        const lo = Math.min(t0, t1), hi = Math.max(t0, t1);
        if (lo - s.length > o.mergeGap || -hi > o.mergeGap) continue;
        const a0 = Math.min(0, lo), a1 = Math.max(s.length, hi);
        const merged = {
          x0: s.x0 + ux * a0, y0: s.y0 + uy * a0, x1: s.x0 + ux * a1, y1: s.y0 + uy * a1,
          length: a1 - a0, support: s.support + t.support,
        };
        list.splice(b, 1);
        list[a] = merged;
        changed = true;
        break outer;
      }
    }
  }
  return list;
}

// The plan's main direction (radians, [0, pi/2)): length-weighted, folded to a quarter turn.
export function mainDirection(segments) {
  const bins = new Float64Array(90);
  for (const s of segments) bins[Math.floor((segAngle(s) * 180 / Math.PI) % 90)] += s.length;
  let best = 0, bestScore = -1;
  for (let b = 0; b < 90; b++) {
    let score = 0;
    for (let d = -3; d <= 3; d++) score += bins[(b + d + 90) % 90];
    if (score > bestScore) { bestScore = score; best = b; }
  }
  let sum = 0, weight = 0;
  for (const s of segments) {
    const deg = (segAngle(s) * 180 / Math.PI) % 90;
    let d = deg - (best + 0.5);
    if (d > 45) d -= 90; if (d < -45) d += 90;
    if (Math.abs(d) <= 3.5) { sum += d * s.length; weight += s.length; }
  }
  return ((best + 0.5 + (weight ? sum / weight : 0)) * Math.PI / 180 + Math.PI / 2) % (Math.PI / 2);
}

// Turns segments within snapDeg of the main direction (or square to it) onto it, about their middle.
export function snapSegments(segments, main, o) {
  const tol = o.snapDeg * Math.PI / 180;
  return segments.map((s) => {
    const a = segAngle(s);
    for (const target of [main, main + Math.PI / 2]) {
      if (angleDiff(a, target) > tol) continue;
      const mx = (s.x0 + s.x1) / 2, my = (s.y0 + s.y1) / 2, h = s.length / 2;
      const ux = Math.cos(target), uy = Math.sin(target);
      return { ...s, x0: mx - ux * h, y0: my - uy * h, x1: mx + ux * h, y1: my + uy * h, snapped: true };
    }
    return { ...s, snapped: false };
  });
}

// Joins walls at corners: an end within cornerGap of the point where its line crosses another
// wall's line (at least minCornerDeg apart), that point also within cornerGap of the other wall
// (an end or along it), moves there. Ends are taken in order (longest walls first), each once.
export function joinCorners(segments, o) {
  const out = segments.map(s => ({ ...s }));
  const minSin = Math.sin(o.minCornerDeg * Math.PI / 180);
  const near = (s, px, py) => {
    const dx = s.x1 - s.x0, dy = s.y1 - s.y0, l2 = dx * dx + dy * dy;
    const t = Math.max(0, Math.min(1, ((px - s.x0) * dx + (py - s.y0) * dy) / l2));
    return Math.hypot(px - s.x0 - t * dx, py - s.y0 - t * dy);
  };
  for (let a = 0; a < out.length; a++) {
    for (const end of [0, 1]) {
      const s = out[a];
      const ex = end ? s.x1 : s.x0, ey = end ? s.y1 : s.y0;
      let best = null, bestMove = o.cornerGap;
      for (let b = 0; b < out.length; b++) {
        if (b === a) continue;
        const r = out[b];
        const ux = s.x1 - s.x0, uy = s.y1 - s.y0, vx = r.x1 - r.x0, vy = r.y1 - r.y0;
        const cross = ux * vy - uy * vx;
        if (Math.abs(cross) < minSin * Math.hypot(ux, uy) * Math.hypot(vx, vy)) continue;
        const t = ((r.x0 - s.x0) * vy - (r.y0 - s.y0) * vx) / cross;
        const px = s.x0 + t * ux, py = s.y0 + t * uy;
        const move = Math.hypot(px - ex, py - ey);
        if (move < bestMove && near(r, px, py) < o.cornerGap) { bestMove = move; best = [px, py]; }
      }
      if (!best) continue;
      if (end) { s.x1 = best[0]; s.y1 = best[1]; } else { s.x0 = best[0]; s.y0 = best[1]; }
      s.length = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    }
  }
  return out;
}

// Each wall's height: the heightQuantile of the heights above the ground of the points within
// heightBand of it (and along it), at least the top of the wall bands. Heights are binned by 0.25 m
// up to 100 m; a grid of 1 m squares lists the walls near each square.
export function wallHeights(points, count, ground, segments, o) {
  const BIN = 0.25, BINS = 400, CELL = 1;
  const reach = o.heightBand + CELL * Math.SQRT1_2;
  const near = new Map();
  segments.forEach((s, w) => {
    const i0 = Math.floor((Math.min(s.x0, s.x1) - reach) / CELL), i1 = Math.floor((Math.max(s.x0, s.x1) + reach) / CELL);
    const j0 = Math.floor((Math.min(s.y0, s.y1) - reach) / CELL), j1 = Math.floor((Math.max(s.y0, s.y1) + reach) / CELL);
    const dx = s.x1 - s.x0, dy = s.y1 - s.y0, l2 = dx * dx + dy * dy || 1;
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
      const cx = (i + 0.5) * CELL, cy = (j + 0.5) * CELL;
      const u = Math.max(0, Math.min(1, ((cx - s.x0) * dx + (cy - s.y0) * dy) / l2));
      if (Math.hypot(cx - s.x0 - u * dx, cy - s.y0 - u * dy) > reach) continue;
      const k = key(i, j);
      if (!near.has(k)) near.set(k, []);
      near.get(k).push(w);
    }
  });
  const bins = new Uint32Array(segments.length * BINS);
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1];
    const list = near.get(key(Math.floor(x / CELL), Math.floor(y / CELL)));
    if (!list) continue;
    const above = points[3 * p + 2] - ground(x, y);
    if (!(above > 0)) continue;
    for (const w of list) {
      const s = segments[w], dx = s.x1 - s.x0, dy = s.y1 - s.y0, l2 = dx * dx + dy * dy || 1;
      const u = ((x - s.x0) * dx + (y - s.y0) * dy) / l2;
      if (u < 0 || u > 1 || Math.abs((x - s.x0) * dy - (y - s.y0) * dx) / Math.sqrt(l2) > o.heightBand) continue;
      bins[w * BINS + Math.min(BINS - 1, Math.floor(above / BIN))]++;
    }
  }
  const top = o.bands[o.bands.length - 1] + o.bandHeight;
  return segments.map((_, w) => {
    let total = 0;
    for (let b = 0; b < BINS; b++) total += bins[w * BINS + b];
    let seen = 0, b = 0;
    for (; b < BINS; b++) {
      seen += bins[w * BINS + b];
      if (seen >= o.heightQuantile * total) break;
    }
    return Math.max(top, total ? (b + 1) * BIN : 0);
  });
}

// The whole pipeline. points: Float32Array xyz (world frame, z up).
export function sitePlan(points, options = {}) {
  const o = { ...SITE_PLAN_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  const ground = groundModel(points, count, o);
  const cells = wallCells(points, count, ground, o);
  const stats = {};
  const raw = wallSegments(cells, o, stats);
  const main = mainDirection(raw);
  // Each wall with the ground height at its middle (to draw it on) and its height.
  const snapped = snapSegments(raw, main, o).sort((a, b) => b.length - a.length);
  const joined = joinCorners(snapped, o).sort((a, b) => b.length - a.length);
  const heights = wallHeights(points, count, ground, joined, o);
  const segments = joined.map((s, w) => ({ ...s, z: ground((s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2), height: heights[w] }));
  return { segments, mainDirection: main, wallCells: cells.length / 2, stats };
}

const fmt = v => (Math.round(v * 1000) / 1000).toString();
const ROOM_FILLS = ['#93c5fd', '#fcd34d', '#86efac', '#f9a8d4', '#c4b5fd', '#fdba74', '#5eead4', '#d9f99d'];

// The dimension lines of the walls at least minLength long: each parallel to its wall, `offset` m off
// it on the side away from the middle of all the walls (outside, for the walls around a building),
// with its length in metres. [{x0, y0, x1, y1, ux, uy (along), nx, ny (towards the line from the
// wall), text}]
export function wallDimensions(segments, minLength = 1, offset = 0.5) {
  let sx = 0, sy = 0, sw = 0;
  for (const s of segments) {
    const L = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    sx += L * (s.x0 + s.x1) / 2; sy += L * (s.y0 + s.y1) / 2; sw += L;
  }
  const cx = sw ? sx / sw : 0, cy = sw ? sy / sw : 0;
  const dims = [];
  for (const s of segments) {
    const L = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    if (!(L >= minLength)) continue;
    const ux = (s.x1 - s.x0) / L, uy = (s.y1 - s.y0) / L;
    let nx = -uy, ny = ux;
    if (((s.x0 + s.x1) / 2 - cx) * nx + ((s.y0 + s.y1) / 2 - cy) * ny < 0) { nx = -nx; ny = -ny; }
    dims.push({ x0: s.x0 + nx * offset, y0: s.y0 + ny * offset, x1: s.x1 + nx * offset, y1: s.y1 + ny * offset, ux, uy, nx, ny,
      text: `${L.toFixed(2)} m` });
  }
  return dims;
}

// Text in SVG; and in a DXF TEXT (one line, a character past ASCII as \\U+XXXX, which CAD reads).
const xmlText = (v) => String(v).replace(/[<&>"]/g, (c) => ({ '<': '&lt;', '&': '&amp;', '>': '&gt;', '"': '&quot;' })[c]);
const dxfText = (v) => [...String(v).replace(/[\u0000-\u001f\u007f]+/g, ' ')]
  .map((c) => (c.codePointAt(0) < 128 ? c : c.codePointAt(0) < 0x10000 ? `\\U+${c.codePointAt(0).toString(16).toUpperCase().padStart(4, '0')}` : '?')).join('');

// An SVG plan in metres (1 user unit = 1 m, y up as in the map): walls, the trajectory (optional,
// [x, y, ...]) and a scale bar over an optional background image ({href, minX, minY, maxX, maxY},
// e.g. the map seen from above); walls at least `labelLength` long carry their length.
// extent: {minX, minY, maxX, maxY} drawn at least (plans of one building's storeys at one scale).
// rooms: [{name, area, x, y, outline: [[x, y], ...]}], drawn under the walls, named with their area;
// openings: [{kind: 'door' | 'window', x0, y0, x1, y1}], gaps in the walls (a door with its leaf and
// swing, a window as two thin lines). dimensions: the walls at least this long (m) get a dimension
// line (wallDimensions) in place of the length labels; a room's height (when known) is under its area.
export function planSvg(segments, { trajectory = null, labelLength = 8, title = '', background = null, extent = null, rooms = null, openings = null,
  dimensions = null } = {}) {
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  const grow = (x, y) => { minX = Math.min(minX, x); maxX = Math.max(maxX, x); minY = Math.min(minY, y); maxY = Math.max(maxY, y); };
  for (const s of segments) { grow(s.x0, s.y0); grow(s.x1, s.y1); }
  if (trajectory) for (let k = 0; k < trajectory.length; k += 2) grow(trajectory[k], trajectory[k + 1]);
  if (background) { grow(background.minX, background.minY); grow(background.maxX, background.maxY); }
  if (extent) { grow(extent.minX, extent.minY); grow(extent.maxX, extent.maxY); }
  if (!Number.isFinite(minX)) { minX = minY = 0; maxX = maxY = 10; }
  const pad = 0.05 * Math.max(maxX - minX, maxY - minY) + 5;
  minX -= pad; minY -= pad; maxX += pad; maxY += pad;
  const w = maxX - minX, h = maxY - minY;
  const stroke = Math.max(0.15, w / 600), font = Math.max(1.2, w / 90);
  // Its size on screen: 8 px a metre, but the longer side 1200 px at least (a building's plan is
  // small) and 2000 px at most.
  const side = Math.max(w, h), pxPerM = Math.min(2000 / side, Math.max(8, 1200 / side));
  const parts = [`<svg xmlns="http://www.w3.org/2000/svg" viewBox="${fmt(minX)} ${fmt(-maxY)} ${fmt(w)} ${fmt(h)}" width="${Math.round(w * pxPerM)}" height="${Math.round(h * pxPerM)}">`,
    `<rect x="${fmt(minX)}" y="${fmt(-maxY)}" width="${fmt(w)}" height="${fmt(h)}" fill="#fff"/>`];
  if (background) {
    parts.push(`<image href="${background.href}" x="${fmt(background.minX)}" y="${fmt(-background.maxY)}" ` +
      `width="${fmt(background.maxX - background.minX)}" height="${fmt(background.maxY - background.minY)}" ` +
      'preserveAspectRatio="none" opacity="0.55"/>');
  }
  if (trajectory && trajectory.length >= 4) {
    const pts = [];
    for (let k = 0; k < trajectory.length; k += 2) pts.push(`${fmt(trajectory[k])},${fmt(-trajectory[k + 1])}`);
    parts.push(`<polyline points="${pts.join(' ')}" fill="none" stroke="#3b82f6" stroke-width="${fmt(stroke)}" stroke-dasharray="${fmt(4 * stroke)} ${fmt(3 * stroke)}" opacity="0.7"/>`);
  }
  if (rooms && rooms.length) {
    parts.push(`<g stroke="none" fill-opacity="0.35">`);
    rooms.forEach((r, k) => {
      parts.push(`<polygon fill="${ROOM_FILLS[k % ROOM_FILLS.length]}" points="${r.outline.map(([x, y]) => `${fmt(x)},${fmt(-y)}`).join(' ')}"/>`);
    });
    parts.push('</g>');
  }
  parts.push(`<g stroke="#111" stroke-width="${fmt(2.5 * stroke)}" stroke-linecap="square">`);
  for (const s of segments) parts.push(`<line x1="${fmt(s.x0)}" y1="${fmt(-s.y0)}" x2="${fmt(s.x1)}" y2="${fmt(-s.y1)}"/>`);
  parts.push('</g>');
  if (openings && openings.length) {
    const gap = [], marks = [];
    for (const op of openings) {
      const w = Math.hypot(op.x1 - op.x0, op.y1 - op.y0);
      if (!(w > 0)) continue;
      const ux = (op.x1 - op.x0) / w, uy = (op.y1 - op.y0) / w;
      gap.push(`<line x1="${fmt(op.x0)}" y1="${fmt(-op.y0)}" x2="${fmt(op.x1)}" y2="${fmt(-op.y1)}"/>`);
      if (op.kind === 'door') {
        // The leaf open square to the wall at its start, and its swing to the other side.
        const lx = op.x0 - uy * w, ly = op.y0 + ux * w;
        marks.push(`<path stroke="#92400e" d="M${fmt(op.x0)},${fmt(-op.y0)} L${fmt(lx)},${fmt(-ly)} A${fmt(w)},${fmt(w)} 0 0 1 ${fmt(op.x1)},${fmt(-op.y1)}"/>`);
      } else {
        const d = 0.8 * stroke;
        for (const k of [-1, 1]) {
          marks.push(`<line stroke="#1d4ed8" x1="${fmt(op.x0 - k * uy * d)}" y1="${fmt(-(op.y0 + k * ux * d))}" x2="${fmt(op.x1 - k * uy * d)}" y2="${fmt(-(op.y1 + k * ux * d))}"/>`);
        }
      }
    }
    parts.push(`<g stroke="#fff" stroke-width="${fmt(3.5 * stroke)}">${gap.join('')}</g>`);
    parts.push(`<g fill="none" stroke-width="${fmt(0.8 * stroke)}">${marks.join('')}</g>`);
  }
  if (dimensions != null) {
    const dims = wallDimensions(segments, dimensions), size = 0.45 * font, tick = 0.25 * size;
    parts.push(`<g stroke="#b91c1c" stroke-width="${fmt(0.5 * stroke)}">`);
    for (const d of dims) {
      parts.push(`<line x1="${fmt(d.x0)}" y1="${fmt(-d.y0)}" x2="${fmt(d.x1)}" y2="${fmt(-d.y1)}"/>`);
      for (const [x, y] of [[d.x0, d.y0], [d.x1, d.y1]]) {
        // An architect's tick: a short slash at 45° across each end.
        const ax = (d.ux + d.nx) * tick, ay = (d.uy + d.ny) * tick;
        parts.push(`<line x1="${fmt(x - ax)}" y1="${fmt(-(y - ay))}" x2="${fmt(x + ax)}" y2="${fmt(-(y + ay))}"/>`);
      }
    }
    parts.push(`</g><g font-family="sans-serif" font-size="${fmt(size)}" fill="#b91c1c" text-anchor="middle">`);
    for (const d of dims) {
      let deg = Math.atan2(-d.uy, d.ux) * 180 / Math.PI;
      if (deg > 90) deg -= 180; if (deg < -90) deg += 180;
      const mx = (d.x0 + d.x1) / 2 + d.nx * 0.4 * size, my = -((d.y0 + d.y1) / 2 + d.ny * 0.4 * size);
      parts.push(`<text x="${fmt(mx)}" y="${fmt(my)}" dy="${fmt(0.35 * size)}" transform="rotate(${fmt(deg)} ${fmt(mx)} ${fmt(my)})">${d.text}</text>`);
    }
    parts.push('</g>');
  }
  parts.push(`<g font-family="sans-serif" font-size="${fmt(font)}" fill="#b91c1c" text-anchor="middle">`);
  for (const s of segments) {
    if (dimensions != null || s.length < labelLength) continue;
    let deg = Math.atan2(-(s.y1 - s.y0), s.x1 - s.x0) * 180 / Math.PI;
    if (deg > 90) deg -= 180; if (deg < -90) deg += 180;
    const mx = (s.x0 + s.x1) / 2, my = -(s.y0 + s.y1) / 2;
    parts.push(`<text x="${fmt(mx)}" y="${fmt(my)}" dy="${fmt(-0.6 * font)}" transform="rotate(${fmt(deg)} ${fmt(mx)} ${fmt(my)})">${s.length.toFixed(1)} m</text>`);
  }
  parts.push('</g>');
  if (rooms && rooms.length) {
    parts.push(`<g font-family="sans-serif" font-size="${fmt(0.6 * font)}" fill="#1e3a8a" text-anchor="middle">`);
    for (const r of rooms) {
      parts.push(`<text x="${fmt(r.x)}" y="${fmt(-r.y)}"><tspan x="${fmt(r.x)}" font-weight="bold">${xmlText(r.name)}</tspan>` +
        `<tspan x="${fmt(r.x)}" dy="${fmt(0.7 * font)}">${r.area.toFixed(1)} m²</tspan>` +
        (Number.isFinite(r.height) ? `<tspan x="${fmt(r.x)}" dy="${fmt(0.6 * font)}" font-size="${fmt(0.45 * font)}">h ${r.height.toFixed(2)} m</tspan>` : '') + '</text>');
    }
    parts.push('</g>');
  }
  // Scale bar: the largest of 1, 2, 5 x 10^k under a fifth of the width.
  const step = [1, 2, 5].flatMap(m => [1, 10, 100, 1000].map(p => m * p)).filter(v => v <= w / 5).sort((a, b) => b - a)[0] || 1;
  const bx = minX + pad / 2, by = -minY - pad / 3;
  parts.push(`<g stroke="#111" stroke-width="${fmt(stroke)}"><line x1="${fmt(bx)}" y1="${fmt(by)}" x2="${fmt(bx + step)}" y2="${fmt(by)}"/>` +
    `<line x1="${fmt(bx)}" y1="${fmt(by - font / 2)}" x2="${fmt(bx)}" y2="${fmt(by)}"/><line x1="${fmt(bx + step)}" y1="${fmt(by - font / 2)}" x2="${fmt(bx + step)}" y2="${fmt(by)}"/></g>`);
  parts.push(`<text x="${fmt(bx + step / 2)}" y="${fmt(by - 0.4 * font)}" font-family="sans-serif" font-size="${fmt(font)}" text-anchor="middle">${step} m</text>`);
  if (title) parts.push(`<text x="${fmt(minX + pad / 2)}" y="${fmt(-maxY + 1.5 * font)}" font-family="sans-serif" font-size="${fmt(1.2 * font)}">${xmlText(title)}</text>`);
  parts.push('</svg>');
  return parts.join('\n');
}

// The same walls as a DXF (R12, metres): one LINE per segment on layer WALLS, its thickness the
// wall's height (when known), so that a CAD program can show the walls standing.
// layer: a segment's layer (WALLS); stacked: each wall at its height z (the storeys of a building).
// rooms: their outlines as closed polylines on roomLayer (ROOMS), named (with the area) on its _NAMES;
// openings: a line each across the opening on openingLayer (DOORS, WINDOWS), at its bottom, as high
// as it is. dimensions: the walls at least this long (m) get a dimension line (wallDimensions: a line,
// a tick at each end and the length as text) on dimensionLayer (DIMENSIONS).
export function planDxf(segments, { layer = () => 'WALLS', stacked = false, rooms = null, roomLayer = () => 'ROOMS', openings = null,
  openingLayer = (op) => (op.kind === 'door' ? 'DOORS' : 'WINDOWS'), dimensions = null, dimensionLayer = () => 'DIMENSIONS' } = {}) {
  const out = ['0', 'SECTION', '2', 'HEADER', '9', '$INSUNITS', '70', '6', '0', 'ENDSEC',
    '0', 'SECTION', '2', 'ENTITIES'];
  if (dimensions != null) {
    // Each storey's walls apart (their middles differ), stacked at its height.
    const groups = new Map();
    for (const s of segments) {
      const key = stacked ? s.storey | 0 : 0;
      if (!groups.has(key)) groups.set(key, []);
      groups.get(key).push(s);
    }
    for (const walls of groups.values()) {
      const name = dimensionLayer(walls[0]), z = stacked ? fmt(walls[0].z || 0) : '0', tick = 0.1;
      const line = (ax, ay, bx, by) => out.push('0', 'LINE', '8', name, '10', fmt(ax), '20', fmt(ay), '30', z, '11', fmt(bx), '21', fmt(by), '31', z);
      for (const d of wallDimensions(walls, dimensions)) {
        line(d.x0, d.y0, d.x1, d.y1);
        for (const [x, y] of [[d.x0, d.y0], [d.x1, d.y1]]) line(x - (d.ux + d.nx) * tick, y - (d.uy + d.ny) * tick, x + (d.ux + d.nx) * tick, y + (d.uy + d.ny) * tick);
        let deg = Math.atan2(d.uy, d.ux) * 180 / Math.PI;
        if (deg > 90) deg -= 180; if (deg < -90) deg += 180;
        const mx = (d.x0 + d.x1) / 2 + d.nx * 0.08, my = (d.y0 + d.y1) / 2 + d.ny * 0.08;
        // Centred (72 = 1, 73 = 0: the second point places it), turned along the wall.
        out.push('0', 'TEXT', '8', name, '10', fmt(mx), '20', fmt(my), '30', z, '40', '0.2', '1', d.text, '50', fmt(deg),
          '72', '1', '11', fmt(mx), '21', fmt(my), '31', z);
      }
    }
  }
  for (const op of openings || []) {
    const z = fmt(stacked ? op.bottom : op.bottom - (op.z || 0));
    out.push('0', 'LINE', '8', openingLayer(op), '39', fmt(op.top - op.bottom),
      '10', fmt(op.x0), '20', fmt(op.y0), '30', z, '11', fmt(op.x1), '21', fmt(op.y1), '31', z);
  }
  for (const r of rooms || []) {
    const z = stacked ? fmt(r.z || 0) : '0', name = roomLayer(r);
    out.push('0', 'POLYLINE', '8', name, '66', '1', '10', '0', '20', '0', '30', z, '70', '1');
    for (const [x, y] of r.outline) out.push('0', 'VERTEX', '8', name, '10', fmt(x), '20', fmt(y), '30', z);
    out.push('0', 'SEQEND', '8', name);
    out.push('0', 'TEXT', '8', `${name}_NAMES`, '10', fmt(r.x), '20', fmt(r.y), '30', z, '40', '0.3', '1',
      `${dxfText(r.name)} ${r.area.toFixed(1)} m2${Number.isFinite(r.height) ? ` h ${r.height.toFixed(2)} m` : ''}`);
  }
  for (const s of segments) {
    out.push('0', 'LINE', '8', layer(s));
    if (s.height) out.push('39', fmt(s.height));  // thickness: CAD shows the wall extruded this high
    const z = stacked ? fmt(s.z || 0) : '0';
    out.push('10', fmt(s.x0), '20', fmt(s.y0), '30', z, '11', fmt(s.x1), '21', fmt(s.y1), '31', z);
  }
  out.push('0', 'ENDSEC', '0', 'EOF');
  return out.join('\n') + '\n';
}

// The map seen from above, for planSvg's background: RGBA pixels, darker where more points fall
// (log scale), `metresPerPixel` each, at most `maxPixels` on the longer side.
export function topView(points, { metresPerPixel = 0.25, maxPixels = 2048 } = {}) {
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (let p = 0; p < points.length; p += 3) {
    const x = points[p], y = points[p + 1];
    if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
    if (x < minX) minX = x; if (x > maxX) maxX = x; if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  if (!Number.isFinite(minX)) return null;
  const res = Math.max(metresPerPixel, Math.max(maxX - minX, maxY - minY) / maxPixels);
  const width = Math.max(1, Math.ceil((maxX - minX) / res)), height = Math.max(1, Math.ceil((maxY - minY) / res));
  const counts = new Uint32Array(width * height);
  for (let p = 0; p < points.length; p += 3) {
    const x = points[p], y = points[p + 1];
    if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
    const i = Math.min(width - 1, Math.floor((x - minX) / res));
    const j = Math.min(height - 1, Math.floor((maxY - y) / res));
    counts[j * width + i]++;
  }
  const occupied = Array.from(counts).filter(c => c > 0).sort((a, b) => a - b);
  const top = Math.log1p(occupied.length ? occupied[Math.floor(0.99 * (occupied.length - 1))] : 1);
  const data = new Uint8ClampedArray(width * height * 4);
  for (let k = 0; k < counts.length; k++) {
    const v = counts[k] ? Math.min(1, Math.log1p(counts[k]) / top) : 0;
    data[4 * k] = data[4 * k + 1] = data[4 * k + 2] = Math.round(255 - 150 * v);
    data[4 * k + 3] = 255;
  }
  return { width, height, data, minX, minY: maxY - height * res, maxX: minX + width * res, maxY, res };
}
