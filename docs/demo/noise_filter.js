// Stray points: points that are not part of anything. Points closer than `link` are joined; a group
// of fewer than `minCluster` points is stray (a lone return in the air, a ghost from a reflection,
// a smear of rain or dust), while walls, the ground, trees and poles hold many more. The result
// depends only on the points, not on their order. Pure JavaScript: web/noise_filter_check.mjs runs
// it in Node.
//
// The work is on a grid of cubes with diagonal `link`, so two points in one cube are always joined:
// each cube is one group to begin with, and two cubes join when any of their points are closer
// than `link` (cubes up to two apart, checked until the first such pair).

// The page's three strengths (strayPointsAlongPath options): a weaker one keeps more.
export const STRAY_LEVELS = {
  light: { link: 1.0, perMetre: 0.02, minCluster: 5 },
  normal: { link: 1.0, perMetre: 0.02, minCluster: 10 },
  strong: { link: 0.7, perMetre: 0.02, minCluster: 20 },
};

const SPAN = 131072;  // cube indices within ±65536 per axis (±18 km at link 0.5): keys below 2^51
const HALF = SPAN / 2;
const cubeKey = (i, j, k) => ((i + HALF) * SPAN + (j + HALF)) * SPAN + (k + HALF);

// Flags (1 = stray) for the first `count` points of `positions` (xyz).
export function strayPoints(positions, count, { link = 0.5, minCluster = 30 } = {}) {
  const flags = new Uint8Array(count);
  if (!count) return flags;
  const size = link / Math.sqrt(3);
  // Points sorted by cube.
  const cubeOf = new Float64Array(count);
  const order = new Uint32Array(count);
  for (let p = 0; p < count; p++) {
    const x = positions[3 * p], y = positions[3 * p + 1], z = positions[3 * p + 2];
    cubeOf[p] = Number.isFinite(x + y + z)
      ? cubeKey(Math.floor(x / size), Math.floor(y / size), Math.floor(z / size)) : -1;
    order[p] = p;
  }
  order.sort((a, b) => cubeOf[a] - cubeOf[b] || a - b);
  const keys = [], start = [], end = [];  // cubes in key order
  for (let n = 0; n < count;) {
    let m = n;
    while (m < count && cubeOf[order[m]] === cubeOf[order[n]]) m++;
    if (cubeOf[order[n]] >= 0) {
      keys.push(cubeOf[order[n]]); start.push(n); end.push(m);
    } else {
      for (let q = n; q < m; q++) flags[order[q]] = 1;  // not a point
    }
    n = m;
  }
  // Union-find over cubes.
  const parent = Int32Array.from(keys, (_, c) => c);
  const find = (c) => {
    while (parent[c] !== c) { parent[c] = parent[parent[c]]; c = parent[c]; }
    return c;
  };
  const link2 = link * link;
  const touch = (a, b) => {
    for (let s = start[a]; s < end[a]; s++) {
      const p = order[s], x = positions[3 * p], y = positions[3 * p + 1], z = positions[3 * p + 2];
      for (let t = start[b]; t < end[b]; t++) {
        const q = order[t], dx = positions[3 * q] - x, dy = positions[3 * q + 1] - y, dz = positions[3 * q + 2] - z;
        if (dx * dx + dy * dy + dz * dz < link2) return true;
      }
    }
    return false;
  };
  // The neighbours of a cube lie in 25 columns (i + di, j + dj, k - 2 .. k + 2), each a run of
  // the sorted keys; as the cubes are taken in key order, each column's start only moves forward.
  // Each pair of cubes is looked at once, from the one with the smaller key.
  const columns = [];
  for (let di = -2; di <= 2; di++) for (let dj = -2; dj <= 2; dj++) columns.push(di * SPAN * SPAN + dj * SPAN);
  const from = new Int32Array(columns.length);
  for (let a = 0; a < keys.length; a++) {
    for (let c = 0; c < columns.length; c++) {
      const lo = keys[a] + columns[c] - 2, hi = lo + 4;
      let b = from[c];
      while (b < keys.length && keys[b] < lo) b++;
      from[c] = b;
      for (; b < keys.length && keys[b] <= hi; b++) {
        if (b <= a) continue;
        const ra = find(a), rb = find(b);
        if (ra !== rb && touch(a, b)) parent[Math.max(ra, rb)] = Math.min(ra, rb);
      }
    }
  }
  const groupSize = new Uint32Array(keys.length);
  for (let c = 0; c < keys.length; c++) groupSize[find(c)] += end[c] - start[c];
  for (let c = 0; c < keys.length; c++) {
    if (groupSize[find(c)] >= minCluster) continue;
    for (let s = start[c]; s < end[c]; s++) flags[order[s]] = 1;
  }
  return flags;
}

// The distance from each point to the nearest pose of `trajectory` (xyz, ...), on a 5 m grid: each
// grid square takes the distance from its centre, so it is within 3.6 m of the true one.
export function rangeFromPath(positions, count, trajectory, cell = 5) {
  const range = new Float32Array(count).fill(Infinity);
  if (!trajectory || trajectory.length < 3) return range;
  // The path, one sample per metre or so.
  const samples = [];
  let lx = Infinity, ly = Infinity, lz = Infinity;
  for (let k = 0; k + 2 < trajectory.length; k += 3) {
    const x = trajectory[k], y = trajectory[k + 1], z = trajectory[k + 2];
    if (!Number.isFinite(x + y + z)) continue;
    if ((x - lx) ** 2 + (y - ly) ** 2 + (z - lz) ** 2 < 1) continue;
    samples.push(x, y, z); lx = x; ly = y; lz = z;
  }
  const near = new Map();  // grid square -> distance from its centre (in 2-D) and the sample's height
  for (let p = 0; p < count; p++) {
    const x = positions[3 * p], y = positions[3 * p + 1], z = positions[3 * p + 2];
    if (!Number.isFinite(x + y + z)) continue;
    const i = Math.floor(x / cell), j = Math.floor(y / cell), key = i * 1048576 + j;
    let best = near.get(key);
    if (best === undefined) {
      const cx = (i + 0.5) * cell, cy = (j + 0.5) * cell;
      let d2 = Infinity, hz = 0;
      for (let s = 0; s < samples.length; s += 3) {
        const e = (samples[s] - cx) ** 2 + (samples[s + 1] - cy) ** 2;
        if (e < d2) { d2 = e; hz = samples[s + 2]; }
      }
      best = [Math.sqrt(d2), hz];
      near.set(key, best);
    }
    range[p] = Math.hypot(best[0], z - best[1]);
  }
  return range;
}

// Stray points of a map made along `trajectory`: the link grows with the distance from the path
// (`perMetre` of it, at least `link`), as the points of what was far from the sensor are sparser.
// Each point is judged at the link of its distance band (link x 1, 1.5, 2, 3, 4).
export const STRAY_BANDS = [1, 1.5, 2, 3, 4];
export function strayPointsAlongPath(positions, count, trajectory, { link = 1.0, perMetre = 0.02, minCluster = 10 } = {}) {
  if (!trajectory || trajectory.length < 3) return strayPoints(positions, count, { link, minCluster });
  const range = rangeFromPath(positions, count, trajectory);
  const band = new Uint8Array(count);
  const used = new Set();
  for (let p = 0; p < count; p++) {
    const want = Math.max(1, perMetre * range[p] / link);
    let b = 0;
    while (b + 1 < STRAY_BANDS.length && STRAY_BANDS[b] < want) b++;
    band[p] = b;
    used.add(b);
  }
  const flags = new Uint8Array(count);
  for (const b of [...used].sort()) {
    const at = strayPoints(positions, count, { link: link * STRAY_BANDS[b], minCluster });
    for (let p = 0; p < count; p++) if (band[p] === b && at[p]) flags[p] = 1;
  }
  return flags;
}
