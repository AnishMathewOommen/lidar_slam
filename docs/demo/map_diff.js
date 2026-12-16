// Two maps of the same place compared (before and after works, two survey runs): the second map
// is aligned to the first (what stands above the ground, seen from above, matched over headings
// and offsets, then ICP), then each point of either map with no point of
// the other within `threshold` is a change: removed (in the first only) or added (in the second
// only). Only where both maps saw the place: a point counts when the other map has points in its
// column (`coverCell` squares seen from above) and the four next to it, so a street driven once is
// not all "removed". Pure JavaScript: web/map_diff_check.mjs runs it in Node.

import { DOUBLE_FROM } from './map_export.js';

export const DIFF_DEFAULTS = {
  threshold: 0.2,   // m, farther than this from the other map is a change
  coverCell: 1,     // m, squares (seen from above) where a map has points count as seen by it
  coarseVoxel: 1,   // m, the clouds for the heading search
  fineVoxel: 0.3,   // m, the clouds for the final ICP
  coarseSample: 4000,
  fineSample: 30000,
  headings: 36,     // tried every 360 / headings degrees
  searchCell: 2,    // m, the squares matched over headings and offsets
  candidates: 6,    // the best matches refined by ICP
};

// A key per cube of side `cell` (coordinates within ±65536 cells: below 2^51, exact in a double).
const SPAN = 131072;
const cubeKey = (x, y, z, cell) => {
  const i = Math.floor(x / cell) + SPAN / 2, j = Math.floor(y / cell) + SPAN / 2, k = Math.floor(z / cell) + SPAN / 2;
  return (i * SPAN + j) * SPAN + k;
};

// Nearest-neighbour lookups within `cell` (at most) among points (xyz): the points sorted by cube.
export class PointIndex {
  constructor(points, cell) {
    const n = points.length / 3;
    this.cell = cell;
    this.points = points;
    const keys = new Float64Array(n);
    for (let p = 0; p < n; p++) keys[p] = cubeKey(points[3 * p], points[3 * p + 1], points[3 * p + 2], cell);
    const order = new Uint32Array(n).map((_, p) => p).sort((a, b) => keys[a] - keys[b]);
    this.order = order;
    this.cubes = new Map();
    for (let s = 0; s < n;) {
      let e = s + 1;
      while (e < n && keys[order[e]] === keys[order[s]]) e++;
      this.cubes.set(keys[order[s]], [s, e]);
      s = e;
    }
  }
  // The squared distance to the nearest point within `cell` of (x, y, z) and its index, or
  // {d2: Infinity, index: -1}.
  nearest(x, y, z, max = this.cell) {
    const c = this.cell, P = this.points;
    const i = Math.floor(x / c) + SPAN / 2, j = Math.floor(y / c) + SPAN / 2, k = Math.floor(z / c) + SPAN / 2;
    let best = max * max, index = -1;
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) for (let dk = -1; dk <= 1; dk++) {
      const range = this.cubes.get(((i + di) * SPAN + (j + dj)) * SPAN + (k + dk));
      if (!range) continue;
      for (let r = range[0]; r < range[1]; r++) {
        const p = this.order[r];
        const ex = P[3 * p] - x, ey = P[3 * p + 1] - y, ez = P[3 * p + 2] - z, d2 = ex * ex + ey * ey + ez * ez;
        if (d2 < best) { best = d2; index = p; }
      }
    }
    return index < 0 ? { d2: Infinity, index } : { d2: best, index };
  }
}

// The centroid of each `voxel` cube (xyz), then at most `limit` of them (evenly picked).
export function downsample(points, voxel, limit = Infinity) {
  const sums = new Map();
  for (let p = 0; p < points.length / 3; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!Number.isFinite(x + y + z)) continue;
    const key = cubeKey(x, y, z, voxel);
    const s = sums.get(key);
    if (s) { s[0] += x; s[1] += y; s[2] += z; s[3]++; } else sums.set(key, [x, y, z, 1]);
  }
  const all = [...sums.entries()].sort((a, b) => a[0] - b[0]).map((e) => e[1]);
  const step = Math.max(1, all.length / limit);
  const out = [];
  for (let f = 0; f < all.length; f += step) {
    const s = all[Math.floor(f)];
    out.push(s[0] / s[3], s[1] / s[3], s[2] / s[3]);
  }
  return Float32Array.from(out);
}

// A rigid transform {R: [9] row-major, t: [3]}.
export const IDENTITY = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
export function apply(T, x, y, z) {
  const R = T.R;
  return [R[0] * x + R[1] * y + R[2] * z + T.t[0], R[3] * x + R[4] * y + R[5] * z + T.t[1], R[6] * x + R[7] * y + R[8] * z + T.t[2]];
}
export function compose(A, B) {  // A after B
  const R = new Array(9);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) R[3 * r + c] = A.R[3 * r] * B.R[c] + A.R[3 * r + 1] * B.R[3 + c] + A.R[3 * r + 2] * B.R[6 + c];
  return { R, t: apply(A, ...B.t) };
}
export function transformCloud(T, points) {
  const out = new Float64Array(points.length);  // 64-bit: a saved frame's coordinates may be large
  for (let p = 0; p < points.length; p += 3) out.set(apply(T, points[p], points[p + 1], points[p + 2]), p);
  return out;
}
const yawTransform = (yaw, t = [0, 0, 0]) => ({ R: [Math.cos(yaw), -Math.sin(yaw), 0, Math.sin(yaw), Math.cos(yaw), 0, 0, 0, 1], t });
export const yawOf = (T) => Math.atan2(T.R[3], T.R[0]);

// The rotation best taking the pairs' `from` onto `to` (Horn's quaternions; Jacobi on the 4x4).
function bestRigid(from, to, n) {
  let fx = 0, fy = 0, fz = 0, tx = 0, ty = 0, tz = 0;
  for (let k = 0; k < n; k++) { fx += from[3 * k]; fy += from[3 * k + 1]; fz += from[3 * k + 2]; tx += to[3 * k]; ty += to[3 * k + 1]; tz += to[3 * k + 2]; }
  fx /= n; fy /= n; fz /= n; tx /= n; ty /= n; tz /= n;
  const S = new Array(9).fill(0);
  for (let k = 0; k < n; k++) {
    const a = [from[3 * k] - fx, from[3 * k + 1] - fy, from[3 * k + 2] - fz], b = [to[3 * k] - tx, to[3 * k + 1] - ty, to[3 * k + 2] - tz];
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) S[3 * r + c] += a[r] * b[c];
  }
  const [xx, xy, xz, yx, yy, yz, zx, zy, zz] = S;
  const N = [
    [xx + yy + zz, yz - zy, zx - xz, xy - yx],
    [yz - zy, xx - yy - zz, xy + yx, zx + xz],
    [zx - xz, xy + yx, -xx + yy - zz, yz + zy],
    [xy - yx, zx + xz, yz + zy, -xx - yy + zz],
  ];
  const V = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
  for (let sweep = 0; sweep < 50; sweep++) {
    let off = 0;
    for (let p = 0; p < 4; p++) for (let q = p + 1; q < 4; q++) off += N[p][q] ** 2;
    if (off < 1e-18) break;
    for (let p = 0; p < 4; p++) for (let q = p + 1; q < 4; q++) {
      if (Math.abs(N[p][q]) < 1e-30) continue;
      const theta = (N[q][q] - N[p][p]) / (2 * N[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 4; k++) {
        const a = N[k][p], b = N[k][q];
        N[k][p] = c * a - s * b; N[k][q] = s * a + c * b;
      }
      for (let k = 0; k < 4; k++) {
        const a = N[p][k], b = N[q][k];
        N[p][k] = c * a - s * b; N[q][k] = s * a + c * b;
      }
      for (let k = 0; k < 4; k++) {
        const a = V[k][p], b = V[k][q];
        V[k][p] = c * a - s * b; V[k][q] = s * a + c * b;
      }
    }
  }
  let m = 0;
  for (let k = 1; k < 4; k++) if (N[k][k] > N[m][m]) m = k;
  const [w, x, y, z] = [V[0][m], V[1][m], V[2][m], V[3][m]];
  const R = [
    w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z,
  ];
  const T = { R, t: [0, 0, 0] };
  const moved = apply(T, fx, fy, fz);
  T.t = [tx - moved[0], ty - moved[1], tz - moved[2]];
  return T;
}

// ICP of `source` onto the indexed target from T: pairs within `index.cell`, the closest `keep`
// share of them, until the step is below a millimetre. {T, inliers (share of source points within
// `inlier` of the target), rms (of those)}.
export function icp(source, index, T, { iterations = 30, keep = 0.8, inlier = index.cell / 2 } = {}) {
  const n = source.length / 3;
  const from = new Float32Array(source.length), to = new Float32Array(source.length);
  for (let it = 0; it < iterations; it++) {
    let m = 0;
    const pairs = [];
    for (let p = 0; p < n; p++) {
      const [x, y, z] = apply(T, source[3 * p], source[3 * p + 1], source[3 * p + 2]);
      const nn = index.nearest(x, y, z);
      if (nn.index < 0) continue;
      pairs.push([nn.d2, x, y, z, nn.index]);
    }
    if (pairs.length < 6) break;
    pairs.sort((a, b) => a[0] - b[0]);
    const use = Math.max(6, Math.floor(keep * pairs.length));
    for (const [, x, y, z, q] of pairs.slice(0, use)) {
      from.set([x, y, z], 3 * m);
      to.set(index.points.subarray(3 * q, 3 * q + 3), 3 * m);
      m++;
    }
    const step = bestRigid(from, to, m);
    T = compose(step, T);
    const moved = Math.hypot(...step.t) + Math.abs(yawOf(step));
    if (moved < 1e-3) break;
  }
  let near = 0, sq = 0;
  for (let p = 0; p < n; p++) {
    const [x, y, z] = apply(T, source[3 * p], source[3 * p + 1], source[3 * p + 2]);
    const nn = index.nearest(x, y, z, inlier);
    if (nn.index >= 0) { near++; sq += nn.d2; }
  }
  return { T, inliers: n ? near / n : 0, rms: near ? Math.sqrt(sq / near) : Infinity };
}

// The points standing at least `above` over the lowest point of their `cell` column: walls, poles,
// cars, trees. A flat ground matches itself at any heading and offset; these do not.
export function standingPoints(points, cell = 1, above = 0.5) {
  const low = new Map();
  for (let p = 0; p < points.length; p += 3) {
    const k = Math.floor(points[p] / cell) * SPAN + Math.floor(points[p + 1] / cell), z = points[p + 2];
    if (!(low.get(k) <= z)) low.set(k, z);
  }
  const out = [];
  for (let p = 0; p < points.length; p += 3) {
    if (points[p + 2] > low.get(Math.floor(points[p] / cell) * SPAN + Math.floor(points[p + 1] / cell)) + above) out.push(points[p], points[p + 1], points[p + 2]);
  }
  return Float32Array.from(out);
}

// Occupied squares of side `cell` (seen from above) of a cloud turned by `yaw`: [[i, j], ...].
function squaresOf(c, yaw, cell) {
  const co = Math.cos(yaw), si = Math.sin(yaw), set = new Set();
  for (let p = 0; p < c.length; p += 3) {
    const x = co * c[p] - si * c[p + 1], y = si * c[p] + co * c[p + 1];
    set.add(Math.floor(x / cell) * SPAN + Math.floor(y / cell));
  }
  return [...set].map((k) => { const i = Math.round(k / SPAN); return [i, k - i * SPAN]; });
}
// The target's squares as a grid, each grown by `grow` squares (so that an edge does not split a
// match): {grid, i0, j0, W, H} with square (i, j) at grid[(j - j0) * W + (i - i0)].
function squareGrid(squares, grow) {
  let i0 = Infinity, j0 = Infinity, i1 = -Infinity, j1 = -Infinity;
  for (const [i, j] of squares) { i0 = Math.min(i0, i); j0 = Math.min(j0, j); i1 = Math.max(i1, i); j1 = Math.max(j1, j); }
  i0 -= grow; j0 -= grow; i1 += grow; j1 += grow;
  const W = i1 - i0 + 1, H = j1 - j0 + 1, grid = new Uint8Array(W * H);
  for (const [i, j] of squares) for (let di = -grow; di <= grow; di++) for (let dj = -grow; dj <= grow; dj++) grid[(j - j0 + dj) * W + (i - i0 + di)] = 1;
  return { grid, i0, j0, i1, j1, W, H };
}
// How many of the source's squares, moved by (oi, oj), land on the target's.
function overlap(g, squares, oi, oj) {
  let score = 0;
  for (const [i, j] of squares) {
    const gi = i + oi - g.i0, gj = j + oj - g.j0;
    if (gi >= 0 && gj >= 0 && gi < g.W && gj < g.H) score += g.grid[gj * g.W + gi];
  }
  return score;
}
// The best offsets of the source's occupied squares (`cell`, seen from above) over the target's,
// turned by each heading: [{yaw, dx, dy, score}], best first. Coarse to fine: every heading and
// offset on squares 4 times larger, then the best `keep` of those on `cell` squares around them.
function planarSearch(target, source, cell, headings, keep = 24) {
  const big = 4 * cell;
  const coarseTarget = squareGrid(squaresOf(target, 0, big), 1), fineTarget = squareGrid(squaresOf(target, 0, cell), 1);
  const coarse = [];
  for (let h = 0; h < headings; h++) {
    const yaw = (2 * Math.PI * h) / headings, sq = squaresOf(source, yaw, big);
    let si0 = Infinity, sj0 = Infinity, si1 = -Infinity, sj1 = -Infinity;
    for (const [i, j] of sq) { si0 = Math.min(si0, i); sj0 = Math.min(sj0, j); si1 = Math.max(si1, i); sj1 = Math.max(sj1, j); }
    for (let oi = coarseTarget.i0 - si1; oi <= coarseTarget.i1 - si0; oi++) for (let oj = coarseTarget.j0 - sj1; oj <= coarseTarget.j1 - sj0; oj++) {
      const score = overlap(coarseTarget, sq, oi, oj);
      if (score) coarse.push({ h, oi, oj, score: score / sq.length });
    }
  }
  coarse.sort((a, b) => b.score - a.score);
  const found = [];
  const fineSquares = new Map();
  for (const c of coarse.slice(0, keep)) {
    const yaw = (2 * Math.PI * c.h) / headings;
    if (!fineSquares.has(c.h)) fineSquares.set(c.h, squaresOf(source, yaw, cell));
    const sq = fineSquares.get(c.h);
    let best = null;
    for (let oi = 4 * c.oi - 4; oi <= 4 * c.oi + 4; oi++) for (let oj = 4 * c.oj - 4; oj <= 4 * c.oj + 4; oj++) {
      const score = overlap(fineTarget, sq, oi, oj);
      if (!best || score > best.score) best = { yaw, dx: oi * cell, dy: oj * cell, score };
    }
    found.push(best);
  }
  return found.sort((a, b) => b.score - a.score);
}

// The transform taking `second` (xyz) onto `first`: the standing points' squares matched over
// headings and offsets, the best few candidates refined by ICP on the standing points, the best of
// those by ICP on all points. {T, inliers (share of the second map within 0.3 m), rms, yaw (rad)}.
export function alignMaps(first, second, options = {}) {
  const o = { ...DIFF_DEFAULTS, ...options };
  const target = downsample(standingPoints(first), o.coarseVoxel), source = downsample(standingPoints(second), o.coarseVoxel, o.coarseSample);
  if (target.length < 9 || source.length < 9) return null;
  // The ground's height in each: a low percentile of all the points.
  const lowZ = (c) => { const z = []; for (let p = 2; p < c.length; p += 3 * Math.max(1, Math.floor(c.length / 30000))) z.push(c[p]); z.sort((a, b) => a - b); return z[Math.floor(0.05 * (z.length - 1))]; };
  const dz = lowZ(first) - lowZ(second);
  const candidates = planarSearch(target, source, o.searchCell, o.headings);
  const tried = [];
  for (const c of candidates) {
    if (tried.length >= o.candidates) break;
    // Skip near-duplicates of a candidate already taken.
    if (tried.some((d) => Math.abs(Math.atan2(Math.sin(d.yaw - c.yaw), Math.cos(d.yaw - c.yaw))) < 0.3 && Math.hypot(d.dx - c.dx, d.dy - c.dy) < 2 * o.searchCell)) continue;
    tried.push(c);
  }
  // The search is good to a square and half a heading step (2.6 m at 30 m): pairs within 4 m first
  // (fewer source points: the wide reach scans many), then 2, then 1.
  const reach4 = new PointIndex(target, 4 * o.coarseVoxel), reach2 = new PointIndex(target, 2 * o.coarseVoxel), reach1 = new PointIndex(target, o.coarseVoxel);
  const sparse = downsample(standingPoints(second), o.coarseVoxel, 1500);
  let best = null;
  for (const c of tried) {
    let T = yawTransform(c.yaw, [c.dx + o.searchCell / 2, c.dy + o.searchCell / 2, dz]);
    T = icp(sparse, reach4, T, { iterations: 25 }).T;
    T = icp(source, reach2, T, { iterations: 20 }).T;
    const r = icp(source, reach1, T, { iterations: 10, inlier: 0.5 * o.coarseVoxel });
    if (!best || r.inliers > best.inliers) best = r;
  }
  const fineTarget = downsample(first, o.fineVoxel), fineSource = downsample(second, o.fineVoxel, o.fineSample);
  let T = best.T;
  for (const reach of [1.5, 0.6]) T = icp(fineSource, new PointIndex(fineTarget, reach), T, { iterations: 30 }).T;
  const r = icp(fineSource, new PointIndex(fineTarget, 0.6), T, { iterations: 1, inlier: 0.3 });
  return { T, inliers: r.inliers, rms: r.rms, yaw: yawOf(T) };
}

// Where the points' map saw: a point at (x, y) is seen when its `cell` column and the four next to
// it hold points (the edge of a map's reach is not counted as seen).
export function coverage(points, cell) {
  const seen = new Set();
  for (let p = 0; p < points.length; p += 3) {
    const i = Math.floor(points[p] / cell), j = Math.floor(points[p + 1] / cell);
    if (Number.isFinite(i + j)) seen.add(i * SPAN + j);
  }
  return (x, y) => {
    const k = Math.floor(x / cell) * SPAN + Math.floor(y / cell);
    return seen.has(k) && seen.has(k + SPAN) && seen.has(k - SPAN) && seen.has(k + 1) && seen.has(k - 1);
  };
}

// Each point of `points` against the other map: 0 kept (a point of it within `threshold`),
// 1 changed (none, where the other map saw), 2 not seen by the other map. {flags, rms (of the
// kept points' distances)}.
export function changes(points, otherIndex, otherSeen, threshold) {
  const n = points.length / 3, flags = new Uint8Array(n);
  let sq = 0, kept = 0;
  for (let p = 0; p < n; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!otherSeen(x, y)) { flags[p] = 2; continue; }
    const nn = otherIndex.nearest(x, y, z, threshold);
    if (nn.index < 0) flags[p] = 1;
    else { sq += nn.d2; kept++; }
  }
  return { flags, rms: kept ? Math.sqrt(sq / kept) : NaN };
}

// The whole comparison: second aligned onto first, then the changes both ways.
// {T, inliers, rms (of the kept points' distances), yaw, aligned (second moved), removed (Uint8Array per first point),
//  added (per second point), counts: {kept, removed, unseenFirst, added, unseenSecond}}.
export function compareMaps(first, second, options = {}) {
  const o = { ...DIFF_DEFAULTS, ...options };
  const a = options.transform ? { T: options.transform, inliers: NaN, rms: NaN, yaw: yawOf(options.transform) } : alignMaps(first, second, o);
  if (!a) return null;
  const aligned = transformCloud(a.T, second);
  const gone = changes(first, new PointIndex(aligned, o.threshold), coverage(aligned, o.coverCell), o.threshold);
  const added = changes(aligned, new PointIndex(first, o.threshold), coverage(first, o.coverCell), o.threshold).flags;
  const removed = gone.flags;
  const count = (f, v) => f.reduce((s, x) => s + (x === v ? 1 : 0), 0);
  return {
    ...a, rms: gone.rms, aligned, removed, added,
    counts: {
      kept: count(removed, 0), removed: count(removed, 1), unseenFirst: count(removed, 2),
      added: count(added, 1), keptSecond: count(added, 0), unseenSecond: count(added, 2),
    },
  };
}

// The comparison as one binary PLY with colours: the first map grey (darker where the second map
// did not see), removed red; the second map's added points green.
export function diffPly(first, second, removed, added) {
  const rows = [];
  for (let p = 0; p < removed.length; p++) rows.push([3 * p, first, removed[p] === 1 ? [220, 38, 38] : removed[p] === 2 ? [90, 90, 90] : [170, 170, 170]]);
  for (let p = 0; p < added.length; p++) if (added[p] === 1) rows.push([3 * p, second, [22, 163, 74]]);
  // Coordinates from DOUBLE_FROM metres on (a projected frame) in 64-bit floats, as map_export.js.
  let wide = false;
  for (const [k, cloud] of rows) if (Math.max(Math.abs(cloud[k]), Math.abs(cloud[k + 1]), Math.abs(cloud[k + 2])) >= DOUBLE_FROM) { wide = true; break; }
  const type = wide ? 'double' : 'float', size = wide ? 8 : 4, stride = 3 * size + 3;
  const header = `ply\nformat binary_little_endian 1.0\ncomment lidarslam map comparison: grey kept, red removed, green added, dark grey seen once\nelement vertex ${rows.length}\nproperty ${type} x\nproperty ${type} y\nproperty ${type} z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n`;
  const head = new TextEncoder().encode(header);
  const out = new Uint8Array(head.length + rows.length * stride);
  out.set(head);
  const view = new DataView(out.buffer);
  let at = head.length;
  for (const [k, cloud, rgb] of rows) {
    for (let a = 0; a < 3; a++) {
      if (wide) view.setFloat64(at + 8 * a, cloud[k + a], true);
      else view.setFloat32(at + 4 * a, cloud[k + a], true);
    }
    out[at + 3 * size] = rgb[0]; out[at + 3 * size + 1] = rgb[1]; out[at + 3 * size + 2] = rgb[2];
    at += stride;
  }
  return out;
}

// The alignment and the counts as CSV (item, value, unit).
// `frame` names the frame of this map the transform leads into (map, or saved when georeferenced).
export function diffCsv(r, { threshold = DIFF_DEFAULTS.threshold, title = '', frame = 'map' } = {}) {
  const f = (v, d = 4) => (Number.isFinite(v) ? (Math.round(v * 10 ** d) / 10 ** d).toString() : '');
  const rows = [['item', 'value', 'unit']];
  if (title) rows.push(['title', title, '']);
  rows.push(['frame', frame, ''], ['threshold', f(threshold, 3), 'm'], ['removed points (first map only)', String(r.counts.removed), ''],
    ['added points (second map only)', String(r.counts.added), ''], ['kept points (first map)', String(r.counts.kept), ''],
    ['first map points not seen by the second', String(r.counts.unseenFirst), ''], ['second map points not seen by the first', String(r.counts.unseenSecond), ''],
    ['alignment inliers (second map within 0.3 m)', f(100 * r.inliers, 1), '%'], ['kept points rms distance', f(r.rms, 4), 'm'],
    ['alignment yaw', f((r.yaw * 180) / Math.PI, 3), 'deg']);
  r.T.R.forEach((v, k) => rows.push([`rotation r${Math.floor(k / 3) + 1}${(k % 3) + 1}`, f(v, 8), '']));
  r.T.t.forEach((v, k) => rows.push([`translation ${'xyz'[k]}`, f(v, 4), 'm']));
  return rows.map((row) => row.join(',')).join('\n') + '\n';
}

// The two maps as one: all of `first`, and the points of `second` moved by T (onto first) that
// have no point of first within `threshold` (what first lacks: the places only second saw and
// what was added), so the overlap is not doubled. {points, fromSecond (count)}.
export function mergeMaps(first, second, T, { threshold = DIFF_DEFAULTS.threshold } = {}) {
  const aligned = transformCloud(T, second);
  const index = new PointIndex(first, threshold);
  const keep = new Uint8Array(aligned.length / 3);
  let n = 0;
  for (let p = 0; p < keep.length; p++) {
    const x = aligned[3 * p], y = aligned[3 * p + 1], z = aligned[3 * p + 2];
    if (Number.isFinite(x + y + z) && index.nearest(x, y, z, threshold).index < 0) { keep[p] = 1; n++; }
  }
  const points = new Float32Array(first.length + 3 * n);
  points.set(first);
  for (let p = 0, at = first.length; p < keep.length; p++) if (keep[p]) { points.set(aligned.subarray(3 * p, 3 * p + 3), at); at += 3; }
  return { points, fromSecond: n };
}

// The changed points (flag 1) gathered into objects: `voxel` cubes holding changed points, joined
// when they touch (26 neighbours); objects of fewer than `minPoints` points or smaller than
// `minSize` across are left out (stray changes). [{count, min: [x, y, z], max, centre, size: [dx,
// dy, dz], footprint (m², the cubes' columns seen from above)}], largest (most points) first.
export function changeObjects(points, flags, { voxel = 0.25, minPoints = 20, minSize = 0.3 } = {}) {
  const cubes = new Map();  // key -> cube number
  const cubeOf = new Int32Array(flags.length).fill(-1);
  const keys = [];
  for (let p = 0; p < flags.length; p++) {
    if (flags[p] !== 1) continue;
    const key = cubeKey(points[3 * p], points[3 * p + 1], points[3 * p + 2], voxel);
    let c = cubes.get(key);
    if (c === undefined) { c = keys.length; cubes.set(key, c); keys.push(key); }
    cubeOf[p] = c;
  }
  const parent = new Int32Array(keys.length).map((_, k) => k);
  const find = (k) => { while (parent[k] !== k) { parent[k] = parent[parent[k]]; k = parent[k]; } return k; };
  for (let c = 0; c < keys.length; c++) {
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) for (let dk = -1; dk <= 1; dk++) {
      const other = cubes.get(keys[c] + (di * SPAN + dj) * SPAN + dk);
      if (other !== undefined && other > c) { const a = find(c), b = find(other); if (a !== b) parent[b] = a; }
    }
  }
  const objects = new Map();
  for (let p = 0; p < flags.length; p++) {
    if (cubeOf[p] < 0) continue;
    const root = find(cubeOf[p]);
    let o = objects.get(root);
    if (!o) { o = { count: 0, min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity], sum: [0, 0, 0], columns: new Set() }; objects.set(root, o); }
    o.count++;
    for (let a = 0; a < 3; a++) {
      const v = points[3 * p + a];
      if (v < o.min[a]) o.min[a] = v;
      if (v > o.max[a]) o.max[a] = v;
      o.sum[a] += v;
    }
    o.columns.add(Math.floor(points[3 * p] / voxel) * SPAN + Math.floor(points[3 * p + 1] / voxel));
  }
  const out = [];
  for (const o of objects.values()) {
    const size = o.max.map((v, a) => v - o.min[a]);
    if (o.count < minPoints || Math.max(...size) < minSize) continue;
    out.push({ count: o.count, min: o.min, max: o.max, centre: o.sum.map((v) => v / o.count), size, footprint: o.columns.size * voxel * voxel });
  }
  return out.sort((a, b) => b.count - a.count);
}

// The objects as CSV, removed and added, moved by `T` (a rigid transform into the saved frame) when
// given: the centre moved, the sizes as measured (along the map's axes).
export function objectsCsv(removed, added, { T = null, frame = 'map' } = {}) {
  const f = (v, d = 3) => (Math.round(v * 10 ** d) / 10 ** d).toString();
  const rows = [['change', 'id', 'centre x', 'centre y', 'centre z', 'size x', 'size y', 'size z', 'footprint m2', 'points', 'frame']];
  for (const [kind, list] of [['removed', removed], ['added', added]]) {
    list.forEach((o, k) => {
      const c = T ? apply(T, ...o.centre) : o.centre;
      rows.push([kind, String(k + 1), f(c[0]), f(c[1]), f(c[2]), f(o.size[0], 2), f(o.size[1], 2), f(o.size[2], 2), f(o.footprint, 2), String(o.count), frame]);
    });
  }
  return rows.map((r) => r.join(',')).join('\n') + '\n';
}
