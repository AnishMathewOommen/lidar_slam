// The map against a design (its IFC, read by ifc_read.js): how far each point is from the nearest
// surface of the design's elements, and per element how far its points are (the points nearest
// it). A point farther than `reach` from every surface is not part of the design (furniture, people,
// what stands outside); the share of the rest within `tolerance` says how well the building was
// built (or how well the map was made) to the design. The map is aligned to the design (map_diff.js
// on points sampled over its surfaces) unless it is already in its frame. Distances are unsigned.
// Pure JavaScript: web/design_check.mjs runs it in Node.
//
// BSD-2-Clause, part of the lidarslam browser demo.

import { PointIndex, apply, downsample, icp, transformCloud } from './map_diff.js';

export const DESIGN_DEFAULTS = {
  tolerance: 0.05,  // m, a point this near its surface is as designed
  reach: 0.5,       // m, farther than this from every surface is not part of the design
  cell: 0.5,        // m, the grid of triangles
  sample: 0.1,      // m, the points sampled over the surfaces to align on
  maxSample: 400000,
};

// The squared distance from p to the triangle (a, b, c) (Ericson, Real-Time Collision Detection 5.1.5).
export function pointTriangle2(px, py, pz, t, o) {
  const ax = t[o], ay = t[o + 1], az = t[o + 2], bx = t[o + 3], by = t[o + 4], bz = t[o + 5], cx = t[o + 6], cy = t[o + 7], cz = t[o + 8];
  const abx = bx - ax, aby = by - ay, abz = bz - az, acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
  const sq = (x, y, z) => x * x + y * y + z * z;
  if (d1 <= 0 && d2 <= 0) return sq(apx, apy, apz);
  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return sq(bpx, bpy, bpz);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); return sq(apx - v * abx, apy - v * aby, apz - v * abz); }
  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return sq(cpx, cpy, cpz);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); return sq(apx - w * acx, apy - w * acy, apz - w * acz); }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return sq(px - (bx + w * (cx - bx)), py - (by + w * (cy - by)), pz - (bz + w * (cz - bz)));
  }
  const denom = 1 / (va + vb + vc), v = vb * denom, w = vc * denom;
  return sq(apx - abx * v - acx * w, apy - aby * v - acy * w, apz - abz * v - acz * w);
}

const SPAN = 131072;
const cellKey = (i, j, k) => ((i + SPAN / 2) * SPAN + (j + SPAN / 2)) * SPAN + (k + SPAN / 2);

// The elements' triangles in a grid of `cell` cubes (each in every cube its box meets).
export class TriangleIndex {
  constructor(elements, cell = DESIGN_DEFAULTS.cell) {
    this.cell = cell;
    let n = 0;
    for (const e of elements) n += e.triangles.length / 9;
    this.tris = new Float64Array(n * 9);
    this.owner = new Int32Array(n);
    const cells = new Map();
    let t = 0;
    elements.forEach((e, k) => {
      const src = e.triangles;
      for (let o = 0; o < src.length; o += 9, t++) {
        this.tris.set(src.subarray(o, o + 9), t * 9);
        this.owner[t] = k;
        let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
        for (let v = 0; v < 9; v += 3) {
          x0 = Math.min(x0, src[o + v]); x1 = Math.max(x1, src[o + v]);
          y0 = Math.min(y0, src[o + v + 1]); y1 = Math.max(y1, src[o + v + 1]);
          z0 = Math.min(z0, src[o + v + 2]); z1 = Math.max(z1, src[o + v + 2]);
        }
        if (![x0, y0, z0, x1, y1, z1].every(Number.isFinite)) continue;
        for (let i = Math.floor(x0 / cell); i <= Math.floor(x1 / cell); i++) {
          for (let j = Math.floor(y0 / cell); j <= Math.floor(y1 / cell); j++) {
            for (let k2 = Math.floor(z0 / cell); k2 <= Math.floor(z1 / cell); k2++) {
              const key = cellKey(i, j, k2);
              let list = cells.get(key);
              if (!list) cells.set(key, (list = []));
              list.push(t);
            }
          }
        }
      }
    });
    this.cells = cells;
    this.count = n;
  }
  // The nearest triangle to (x, y, z) within `reach`: {d (m), element (index)} or null.
  nearest(x, y, z, reach) {
    const c = this.cell, r = Math.ceil(reach / c);
    const i0 = Math.floor(x / c), j0 = Math.floor(y / c), k0 = Math.floor(z / c);
    let best = reach * reach, owner = -1;
    const seen = this._seen || (this._seen = new Int32Array(this.count).fill(-1));
    const stamp = (this._stamp = ((this._stamp || 0) + 1) | 0);
    for (let i = i0 - r; i <= i0 + r; i++) for (let j = j0 - r; j <= j0 + r; j++) for (let k = k0 - r; k <= k0 + r; k++) {
      const list = this.cells.get(cellKey(i, j, k));
      if (!list) continue;
      for (const t of list) {
        if (seen[t] === stamp) continue;
        seen[t] = stamp;
        const d2 = pointTriangle2(x, y, z, this.tris, t * 9);
        if (d2 < best) { best = d2; owner = this.owner[t]; }
      }
    }
    return owner < 0 ? null : { d: Math.sqrt(best), element: owner };
  }
}

// Points sampled over the elements' surfaces every `spacing` (about), for aligning the map on.
export function surfacePoints(elements, spacing = DESIGN_DEFAULTS.sample, max = DESIGN_DEFAULTS.maxSample) {
  const out = [];
  let area = 0;
  for (const e of elements) {
    const t = e.triangles;
    for (let o = 0; o < t.length; o += 9) area += triangleArea(t, o);
  }
  const step = Math.max(spacing, Math.sqrt(area / max));
  let carry = 0;
  for (const e of elements) {
    const t = e.triangles;
    for (let o = 0; o < t.length; o += 9) {
      // As many points as the area holds (the fraction carried over), at fixed spots of the triangle.
      carry += triangleArea(t, o) / (step * step);
      const n = Math.floor(carry);
      carry -= n;
      for (let s = 0; s < n; s++) {
        // A low-discrepancy spread over the triangle.
        let u = ((s + 0.5) * 0.7548776662) % 1, v = ((s + 0.5) * 0.5698402910) % 1;
        if (u + v > 1) { u = 1 - u; v = 1 - v; }
        for (let a = 0; a < 3; a++) out.push(t[o + a] + u * (t[o + 3 + a] - t[o + a]) + v * (t[o + 6 + a] - t[o + a]));
      }
    }
  }
  return Float32Array.from(out);
}
function triangleArea(t, o) {
  const ux = t[o + 3] - t[o], uy = t[o + 4] - t[o + 1], uz = t[o + 5] - t[o + 2];
  const vx = t[o + 6] - t[o], vy = t[o + 7] - t[o + 1], vz = t[o + 8] - t[o + 2];
  return 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
}

// Each point's distance to the design (NaN: farther than reach) and the element it is nearest.
export function deviations(points, index, reach = DESIGN_DEFAULTS.reach) {
  const n = Math.floor(points.length / 3);
  const distance = new Float32Array(n), element = new Int32Array(n);
  for (let p = 0; p < n; p++) {
    const hit = index.nearest(points[3 * p], points[3 * p + 1], points[3 * p + 2], reach);
    distance[p] = hit ? hit.d : NaN;
    element[p] = hit ? hit.element : -1;
  }
  return { distance, element };
}

const quantile = (sorted, q) => (sorted.length ? sorted[Math.min(sorted.length - 1, Math.floor(q * (sorted.length - 1) + 0.5))] : NaN);

// The summary: {points, near (within reach), within (within tolerance), median, p90, rms (of the
// near ones), elements: [{index, guid, type, name, storey, points, median, p90, within}] for each
// element with points, the farthest (by median) first}.
export function designSummary(distance, element, elements, tolerance = DESIGN_DEFAULTS.tolerance) {
  const near = [];
  let sq = 0, within = 0;
  const per = elements.map(() => []);
  for (let p = 0; p < distance.length; p++) {
    const d = distance[p];
    if (!Number.isFinite(d)) continue;
    near.push(d);
    sq += d * d;
    if (d <= tolerance) within++;
    per[element[p]].push(d);
  }
  near.sort((a, b) => a - b);
  const list = [];
  per.forEach((ds, k) => {
    if (!ds.length) return;
    ds.sort((a, b) => a - b);
    const e = elements[k];
    list.push({ index: k, guid: e.guid, type: e.type, name: e.name, storey: e.storey, points: ds.length,
      median: quantile(ds, 0.5), p90: quantile(ds, 0.9), within: ds.filter((d) => d <= tolerance).length / ds.length });
  });
  list.sort((a, b) => b.median - a.median);
  return { points: distance.length, near: near.length, within, median: quantile(near, 0.5), p90: quantile(near, 0.9),
    rms: near.length ? Math.sqrt(sq / near.length) : NaN, elements: list, tolerance };
}

// ------------------------------------------------------------------------------- aligning ---
// Inside a building the occupied squares seen from above are its whole footprint, at any heading;
// its walls are not. The walls' cells (seen from above, `cell` squares spanning at least `tall`
// of height) give each cloud's main direction (the turn, within 90°, at which their projections on
// two square axes are sharpest), so four headings are left; each heading's offsets come from the
// walls' projections on those axes (and the heights' on the vertical), matched, and ICP picks the
// best of the candidates and refines it.
const WALL_CELL = 0.1, WALL_TALL = 0.8;
function wallCells(points, cell = WALL_CELL, tall = WALL_TALL) {
  const columns = new Map();
  for (let p = 0; p < points.length; p += 3) {
    const k = Math.floor(points[p] / cell) * SPAN + Math.floor(points[p + 1] / cell);
    let set = columns.get(k);
    if (!set) columns.set(k, (set = new Set()));
    set.add(Math.floor(points[p + 2] / cell));
  }
  const out = [];
  const need = Math.round(tall / cell);
  for (const [k, set] of columns) {
    if (set.size < need) continue;
    const i = Math.round(k / SPAN);
    out.push((i + 0.5) * cell, (k - i * SPAN + 0.5) * cell);
  }
  return Float64Array.from(out);
}
// How sharp the cells' projections are on the axes turned by `angle`: the sum of squared counts.
function sharpness(cells, angle, bin = WALL_CELL) {
  const c = Math.cos(angle), s = Math.sin(angle);
  const u = new Map(), v = new Map();
  for (let p = 0; p < cells.length; p += 2) {
    const a = Math.floor((c * cells[p] + s * cells[p + 1]) / bin), b = Math.floor((-s * cells[p] + c * cells[p + 1]) / bin);
    u.set(a, (u.get(a) || 0) + 1);
    v.set(b, (v.get(b) || 0) + 1);
  }
  let score = 0;
  for (const n of u.values()) score += n * n;
  for (const n of v.values()) score += n * n;
  return score;
}
// The cells' main direction, within [0, 90°).
function mainDirection(cells) {
  let best = 0, bestScore = -1;
  for (let d = 0; d < 90; d += 1) { const sc = sharpness(cells, (d * Math.PI) / 180); if (sc > bestScore) { bestScore = sc; best = d; } }
  let fine = best;
  for (let d = best - 1; d <= best + 1; d += 0.1) { const sc = sharpness(cells, (d * Math.PI) / 180); if (sc > bestScore) { bestScore = sc; fine = d; } }
  return (((fine % 90) + 90) % 90) * Math.PI / 180;
}
// A cloud's histogram along a direction (or of heights), `bin` wide: {start (bin index), counts}.
function profile(values, bin) {
  let lo = Infinity, hi = -Infinity;
  for (const v of values) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  const start = Math.floor(lo / bin), counts = new Float64Array(Math.floor(hi / bin) - start + 1);
  for (const v of values) counts[Math.floor(v / bin) - start]++;
  return { start, counts };
}
// The best shifts (in m, of `b` onto `a`) of two profiles: [{shift, score}], the best `keep`, apart.
function bestShifts(a, b, bin, keep = 3) {
  const scores = [];
  for (let s = -b.counts.length + 1; s < a.counts.length; s++) {
    let sc = 0;
    for (let k = Math.max(0, -s); k < b.counts.length && k + s < a.counts.length; k++) sc += Math.sqrt(a.counts[k + s] * b.counts[k]);
    scores.push({ shift: (a.start + s - b.start) * bin, score: sc });
  }
  scores.sort((x, y) => y.score - x.score);
  const out = [];
  for (const c of scores) {
    if (out.length >= keep) break;
    if (out.some((o) => Math.abs(o.shift - c.shift) < 1)) continue;
    out.push(c);
  }
  return out;
}
const yawT = (yaw, t) => ({ R: [Math.cos(yaw), -Math.sin(yaw), 0, Math.sin(yaw), Math.cos(yaw), 0, 0, 0, 1], t });

// The transform taking the map (points) onto the design (its surface points, `sample`):
// {T, inliers, rms} or null.
export function alignToDesign(sample, points) {
  const designCells = wallCells(sample), mapCells = wallCells(points);
  if (designCells.length < 20 || mapCells.length < 20) return null;
  const dDesign = mainDirection(designCells), dMap = mainDirection(mapCells);
  // Heights: of all points, 0.1 m bins.
  const heights = (c) => { const z = []; for (let p = 2; p < c.length; p += 3) z.push(c[p]); return z; };
  const zShift = bestShifts(profile(heights(sample), 0.1), profile(heights(points), 0.1), 0.1, 1)[0].shift;
  // On the design's axes.
  const cu = Math.cos(dDesign), su = Math.sin(dDesign);
  const along = (cells, f) => { const out = []; for (let p = 0; p < cells.length; p += 2) out.push(f(cells[p], cells[p + 1])); return out; };
  const U = (x, y) => cu * x + su * y, V = (x, y) => -su * x + cu * y;
  const designU = profile(along(designCells, U), WALL_CELL), designV = profile(along(designCells, V), WALL_CELL);
  // The design's wall cells as a grid of `GRID` squares (grown by one), to score a candidate by.
  const GRID = 0.2, occupied = new Set();
  for (let p = 0; p < designCells.length; p += 2) {
    const i = Math.floor(designCells[p] / GRID), j = Math.floor(designCells[p + 1] / GRID);
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) occupied.add((i + di) * SPAN + (j + dj));
  }
  const overlap = (yaw, t) => {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    let hit = 0, n = 0;
    for (let p = 0; p < mapCells.length; p += 2 * Math.max(1, Math.floor(mapCells.length / 40000))) {
      const x = c * mapCells[p] - s * mapCells[p + 1] + t[0], y = s * mapCells[p] + c * mapCells[p + 1] + t[1];
      n++;
      if (occupied.has(Math.floor(x / GRID) * SPAN + Math.floor(y / GRID))) hit++;
    }
    return hit / Math.max(1, n);
  };
  const target = downsample(sample, 0.25), source = downsample(points, 0.25, 5000);
  const reach1 = new PointIndex(target, 1), reach03 = new PointIndex(target, 0.3);
  const candidates = [];
  for (let k = 0; k < 4; k++) {
    const yaw = dDesign - dMap + (k * Math.PI) / 2;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const turned = new Float64Array(mapCells.length);
    for (let p = 0; p < mapCells.length; p += 2) { turned[p] = c * mapCells[p] - s * mapCells[p + 1]; turned[p + 1] = s * mapCells[p] + c * mapCells[p + 1]; }
    const shiftsU = bestShifts(designU, profile(along(turned, U), WALL_CELL), WALL_CELL);
    const shiftsV = bestShifts(designV, profile(along(turned, V), WALL_CELL), WALL_CELL);
    for (const a of shiftsU) for (const b of shiftsV) {
      // The shift along the design's axes, back in x, y.
      const t = [cu * a.shift - su * b.shift, su * a.shift + cu * b.shift, zShift];
      candidates.push({ yaw, t, score: overlap(yaw, t) });
    }
  }
  // The best few by their walls' overlap, refined by ICP; the one most points agree with.
  candidates.sort((a, b) => b.score - a.score);
  let best = null;
  for (const cand of candidates.slice(0, 4)) {
    const T = icp(source, reach1, yawT(cand.yaw, cand.t), { iterations: 15 }).T;
    const r = icp(source, reach03, T, { iterations: 15, inlier: 0.1 });
    if (!best || r.inliers > best.inliers) best = r;
  }
  const fine = downsample(points, 0.1, 40000), fineTarget = new PointIndex(downsample(sample, 0.05), 0.3);
  const r = icp(fine, fineTarget, best.T, { iterations: 30, inlier: 0.1 });
  return r.inliers >= best.inliers ? r : best;
}

// The map against the design: aligned to it (unless `transform` is given: the map's points to the
// design's frame), each point's distance, the summary. points: the map (xyz, Float32Array).
export function compareDesign(points, elements, options = {}) {
  const o = { ...DESIGN_DEFAULTS };
  for (const [k, v] of Object.entries(options)) if (v !== undefined) o[k] = v;
  let T = o.transform || null, inliers = null, rms = null;
  if (!T) {
    const sample = surfacePoints(elements, o.sample, o.maxSample);
    const a = alignToDesign(sample, points);
    if (!a) return null;
    ({ T, inliers, rms } = a);
  }
  const moved = T ? transformCloud(T, points) : points;
  const index = new TriangleIndex(elements, o.cell);
  const { distance, element } = deviations(moved, index, o.reach);
  return { T, inliers, rms, distance, element, summary: designSummary(distance, element, elements, o.tolerance) };
}

// The summary as CSV: the totals, then a row per element (the farthest first).
export function designCsv(summary, { title = '', reach = DESIGN_DEFAULTS.reach } = {}) {
  const q = (v) => (/[",\n\r]/.test(String(v)) ? `"${String(v).replace(/"/g, '""')}"` : String(v));
  const cm = (v) => (Number.isFinite(v) ? (100 * v).toFixed(1) : '');
  const s = summary;
  const lines = [
    `# ${title || 'lidarslam: the map against the design'}`,
    `# points ${s.points}; within ${reach} m of the design ${s.near}; within ${s.tolerance} m ${s.within} (${s.near ? ((100 * s.within) / s.near).toFixed(1) : 0} % of those)`,
    `# distance to the design (cm): median ${cm(s.median)}, p90 ${cm(s.p90)}, rms ${cm(s.rms)}`,
    'guid,type,name,storey,points,median_cm,p90_cm,within_tolerance_pct',
  ];
  for (const e of s.elements) {
    lines.push([q(e.guid), e.type, q(e.name), q(e.storey), e.points, cm(e.median), cm(e.p90), (100 * e.within).toFixed(1)].join(','));
  }
  return lines.join('\n') + '\n';
}

// A distance's colour (r, g, b in 0..1): green within the tolerance, yellow to red up to three
// times it, red beyond, grey when not part of the design (NaN).
export function designColor(d, tolerance = DESIGN_DEFAULTS.tolerance) {
  if (!Number.isFinite(d)) return [0.42, 0.45, 0.5];
  if (d <= tolerance) return [0.13, 0.77, 0.37];
  const u = Math.min(1, (d - tolerance) / (2 * tolerance));
  return [0.98, 0.8 * (1 - u) + 0.15 * u, 0.15];
}

// The map coloured by its distance to the design, as binary PLY (x, y, z as float; red, green,
// blue; the distance in m as float, NaN where not part of the design).
export function designPly(points, distance, tolerance = DESIGN_DEFAULTS.tolerance) {
  const n = distance.length;
  const header = 'ply\nformat binary_little_endian 1.0\ncomment lidarslam: the map against the design (distance in m; nan: not part of the design)\n' +
    `element vertex ${n}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty float distance\nend_header\n`;
  const head = new TextEncoder().encode(header);
  const out = new Uint8Array(head.length + n * 19);
  out.set(head);
  const view = new DataView(out.buffer, head.length);
  for (let p = 0; p < n; p++) {
    const o = p * 19, c = designColor(distance[p], tolerance);
    view.setFloat32(o, points[3 * p], true); view.setFloat32(o + 4, points[3 * p + 1], true); view.setFloat32(o + 8, points[3 * p + 2], true);
    view.setUint8(o + 12, Math.round(255 * c[0])); view.setUint8(o + 13, Math.round(255 * c[1])); view.setUint8(o + 14, Math.round(255 * c[2]));
    view.setFloat32(o + 15, distance[p], true);
  }
  return out;
}
