// The map's objects as separate pieces, and what each looks like, for telling them apart (a car, a
// tree, a pole, a person, a hedge...). Pure JavaScript: web/segments_check.mjs runs it in Node.
//
// - Pieces: the points that are not ground, building or noise (classify.js) and stand at least
//   `minHeight` above the ground, on `voxel` cubes; cubes touching (by a face, an edge or a corner)
//   make one piece. Pieces of fewer than `minPoints` points are left out. Trees and poles found
//   already (poles.js growCrowns: each one's points) can be given as `owned`: each is its own piece,
//   so trees whose crowns touch, or a tree over a parked car, are not one piece.
// - What a piece looks like (`FEATURES`, one number each, the same whatever the map's frame):
//   its size (the height of its top and bottom above the ground, its length and width seen from
//   above, along its own main axis), its shape (from the spread of its points: along a line, on a
//   plane, or all round; whether the line stands up or the plane lies flat), how the points are
//   spread up it (the parts in its lower, middle and upper thirds, and how wide its top third is
//   against its bottom third), and how full its box is.

import { LAS_CLASS } from './classify.js';

export const SEGMENT_DEFAULTS = {
  voxel: 0.3,      // m
  minHeight: 0.1,  // m above the ground
  minPoints: 15,
};

export const FEATURES = [
  'top', 'bottom', 'height', 'length', 'width', 'footprint', 'log_points', 'fill',
  'linearity', 'planarity', 'scattering', 'line_upright', 'plane_flat',
  'low_part', 'middle_part', 'high_part', 'top_width', 'bottom_width', 'top_over_bottom', 'aspect',
];

const OFFSET = 4096, SPAN = 8192;  // voxel indices -4096..4095 each way: ±1200 m at 0.3 m

// points: xyz; classified: classifyPoints' result for them; options.owned: lists of point indices,
// each a piece of its own (first). {of: Int32Array (each point's piece, or -1), pieces: [{points:
// Int32Array (indices), features: Float64Array (FEATURES), x, y, ground, top}]} (x, y: the middle
// of its points; ground: the ground there; top: its highest point above it).
export function segmentObjects(points, classified, options = {}) {
  const o = { ...SEGMENT_DEFAULTS, ...options };
  const { classes, ground } = classified;
  const count = Math.floor(points.length / 3);
  const of = new Int32Array(count).fill(-1);
  const height = new Float32Array(count);
  // Cubes of the points kept.
  const cubeOf = new Map();
  const cubes = [];
  const pointCube = new Int32Array(count).fill(-1);
  const kept = (p) => {
    const c = classes[p];
    if (c === LAS_CLASS.ground || c === LAS_CLASS.building || c === LAS_CLASS.noise) return false;
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    const g = ground(x, y);
    if (!Number.isFinite(g) || z - g < o.minHeight) return false;
    height[p] = z - g;
    return true;
  };
  // The pieces given.
  const lists = [];
  const taken = new Uint8Array(count);
  for (const own of o.owned || []) {
    const idx = [];
    for (const p of own) if (!taken[p] && kept(p)) { taken[p] = 1; idx.push(p); }
    if (idx.length < o.minPoints) { for (const p of idx) taken[p] = 0; continue; }
    const cubes = new Set(idx.map((p) => `${Math.floor(points[3 * p] / o.voxel)},${Math.floor(points[3 * p + 1] / o.voxel)},${Math.floor(points[3 * p + 2] / o.voxel)}`)).size;
    for (const p of idx) of[p] = lists.length;
    lists.push({ points: Int32Array.from(idx), n: idx.length, cubes });
  }
  for (let p = 0; p < count; p++) {
    if (taken[p] || !kept(p)) continue;
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    const i = Math.floor(x / o.voxel), j = Math.floor(y / o.voxel), k = Math.floor(z / o.voxel);
    if (Math.abs(i) >= OFFSET || Math.abs(j) >= OFFSET || Math.abs(k) >= OFFSET) continue;
    const key = ((i + OFFSET) * SPAN + (j + OFFSET)) * SPAN + (k + OFFSET);
    let v = cubeOf.get(key);
    if (v === undefined) { v = cubes.length; cubeOf.set(key, v); cubes.push(key); }
    pointCube[p] = v;
  }
  // Touching cubes joined (union-find).
  const parent = new Int32Array(cubes.length);
  for (let v = 0; v < parent.length; v++) parent[v] = v;
  const find = (v) => { while (parent[v] !== v) { parent[v] = parent[parent[v]]; v = parent[v]; } return v; };
  for (let v = 0; v < cubes.length; v++) {
    const key = cubes[v];
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) for (let dk = -1; dk <= 1; dk++) {
      if (di < 0 || (di === 0 && (dj < 0 || (dj === 0 && dk <= 0)))) continue;  // each pair once
      const w = cubeOf.get(key + (di * SPAN + dj) * SPAN + dk);
      if (w === undefined) continue;
      const a = find(v), b = find(w);
      if (a !== b) parent[Math.max(a, b)] = Math.min(a, b);
    }
  }
  // The pieces' points, and their cubes.
  const sizes = new Map();
  for (let p = 0; p < count; p++) if (pointCube[p] >= 0) { const r = find(pointCube[p]); sizes.set(r, (sizes.get(r) || 0) + 1); }
  const index = new Map();
  for (const [r, n] of sizes) if (n >= o.minPoints) { index.set(r, lists.length); lists.push({ points: new Int32Array(n), n: 0, cubes: 0 }); }
  for (let v = 0; v < cubes.length; v++) { const s = index.get(find(v)); if (s !== undefined) lists[s].cubes++; }
  for (let p = 0; p < count; p++) {
    if (pointCube[p] < 0) continue;
    const s = index.get(find(pointCube[p]));
    if (s === undefined) continue;
    of[p] = s;
    lists[s].points[lists[s].n++] = p;
  }
  const pieces = lists.map((l) => describe(points, height, l.points, l.cubes, o.voxel));
  return { of, pieces };
}

// A piece's FEATURES (and where it is).
function describe(points, height, idx, cubes, voxel) {
  const n = idx.length;
  let mx = 0, my = 0, mz = 0, top = -Infinity, bottom = Infinity;
  for (const p of idx) {
    mx += points[3 * p]; my += points[3 * p + 1]; mz += points[3 * p + 2];
    top = Math.max(top, height[p]); bottom = Math.min(bottom, height[p]);
  }
  mx /= n; my /= n; mz /= n;
  let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
  for (const p of idx) {
    const dx = points[3 * p] - mx, dy = points[3 * p + 1] - my, dz = points[3 * p + 2] - mz;
    xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
  }
  const { values, vectors } = eigenSymmetric3([xx / n, xy / n, xz / n, yy / n, yz / n, zz / n]);
  const [l1, l2, l3] = values.map((v) => Math.max(v, 0));
  const s = l1 || 1e-12;
  // Seen from above, along its own main axis.
  const a = 0.5 * Math.atan2(2 * xy, xx - yy), ux = Math.cos(a), uy = Math.sin(a);
  let lo = Infinity, hi = -Infinity, lo2 = Infinity, hi2 = -Infinity;
  for (const p of idx) {
    const dx = points[3 * p] - mx, dy = points[3 * p + 1] - my;
    const u = dx * ux + dy * uy, v = -dx * uy + dy * ux;
    lo = Math.min(lo, u); hi = Math.max(hi, u); lo2 = Math.min(lo2, v); hi2 = Math.max(hi2, v);
  }
  const length = Math.max(hi - lo, hi2 - lo2), width = Math.min(hi - lo, hi2 - lo2);
  // Up it: thirds of its height.
  const tall = Math.max(top - bottom, 1e-6);
  const parts = [0, 0, 0];
  const spread = [[Infinity, -Infinity, Infinity, -Infinity], null, [Infinity, -Infinity, Infinity, -Infinity]];
  for (const p of idx) {
    const t = Math.min(2, Math.floor((3 * (height[p] - bottom)) / tall));
    parts[t]++;
    const b = spread[t];
    if (!b) continue;
    const x = points[3 * p], y = points[3 * p + 1];
    b[0] = Math.min(b[0], x); b[1] = Math.max(b[1], x); b[2] = Math.min(b[2], y); b[3] = Math.max(b[3], y);
  }
  const across = (b) => (b[1] >= b[0] ? Math.max(b[1] - b[0], b[3] - b[2]) : 0);
  const topWidth = across(spread[2]), bottomWidth = across(spread[0]);
  const boxCubes = Math.max(1, Math.ceil(length / voxel) * Math.ceil(Math.max(width, voxel) / voxel) * Math.ceil(tall / voxel));
  const features = Float64Array.from([
    top, bottom, top - bottom, length, width, length * width, Math.log10(n), Math.min(1, cubes / boxCubes),
    (l1 - l2) / s, (l2 - l3) / s, l3 / s, Math.abs(vectors[0][2]), Math.abs(vectors[2][2]),
    parts[0] / n, parts[1] / n, parts[2] / n, topWidth, bottomWidth, (topWidth + 0.1) / (bottomWidth + 0.1),
    (top - bottom) / Math.max(length, 0.1),
  ]);
  return { points: idx, features, x: mx, y: my, ground: mz - meanHeight(height, idx), top };
}
const meanHeight = (height, idx) => { let s = 0; for (const p of idx) s += height[p]; return s / idx.length; };

// Eigenvalues (largest first) and unit eigenvectors of [a b c; b d e; c e f] (Jacobi).
export function eigenSymmetric3([a, b, c, d, e, f]) {
  const m = [[a, b, c], [b, d, e], [c, e, f]];
  const v = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 50; sweep++) {
    const off = m[0][1] ** 2 + m[0][2] ** 2 + m[1][2] ** 2;
    if (off < 1e-24) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      if (Math.abs(m[p][q]) < 1e-30) continue;
      const theta = (m[q][q] - m[p][p]) / (2 * m[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const cs = 1 / Math.sqrt(t * t + 1), sn = t * cs;
      for (let k = 0; k < 3; k++) {
        const mkp = m[k][p], mkq = m[k][q];
        m[k][p] = cs * mkp - sn * mkq; m[k][q] = sn * mkp + cs * mkq;
      }
      for (let k = 0; k < 3; k++) {
        const mpk = m[p][k], mqk = m[q][k];
        m[p][k] = cs * mpk - sn * mqk; m[q][k] = sn * mpk + cs * mqk;
      }
      for (let k = 0; k < 3; k++) {
        const vkp = v[k][p], vkq = v[k][q];
        v[k][p] = cs * vkp - sn * vkq; v[k][q] = sn * vkp + cs * vkq;
      }
    }
  }
  const order = [0, 1, 2].sort((i, j) => m[j][j] - m[i][i]);
  return { values: order.map((i) => m[i][i]), vectors: order.map((i) => [v[0][i], v[1][i], v[2][i]]) };
}

// The kinds a person names pieces by (others can be used: a model learns whatever names it is given).
export const OBJECT_KINDS = ['car', 'tree', 'pole', 'person', 'vegetation', 'sign', 'fence', 'building', 'other'];

// The pieces as CSV, in the saved frame when `T` ({yaw, tx, ty, tz}) is given: where each stands
// (its points' middle, the ground there), its top above the ground, its points, and its kind, named
// by hand or guessed (with the model's chance).
export function piecesCsv(pieces, kinds, { T = null, frame = 'map', title = '' } = {}) {
  const f = (v, d = 3) => (Math.round(v * 10 ** d) / 10 ** d).toFixed(d);
  const c = T ? Math.cos(T.yaw) : 1, s = T ? Math.sin(T.yaw) : 0;
  const rows = [];
  if (title) rows.push(`# ${title}`);
  rows.push(`# frame: ${frame}`);
  rows.push('id,x,y,ground_z,top,points,kind,named,chance');
  pieces.forEach((p, k) => {
    const x = T ? c * p.x - s * p.y + T.tx : p.x, y = T ? s * p.x + c * p.y + T.ty : p.y;
    const z = p.ground + (T ? T.tz || 0 : 0);
    const kind = kinds[k] || {};
    const name = String(kind.kind || '').replace(/[",\n]/g, ' ');
    rows.push([k + 1, f(x), f(y), f(z), f(p.top, 2), p.points, name, kind.named ? 'yes' : kind.kind ? 'no' : '',
      kind.named || kind.chance === undefined ? '' : f(kind.chance, 2)].join(','));
  });
  return rows.join('\n') + '\n';
}
