// The map's points sorted into the ASPRS LAS classes a GIS or CAD tool reads: ground (2), building
// (6), low noise (7) and unclassified (1) for the rest (poles.js classTrees then makes the trees'
// points high vegetation, 5). Pure JavaScript: web/classify_check.mjs runs
// it in Node.
//
// - Ground: within `groundBand` of the terrain model (terrain.js terrainGrid over site_plan.js's
//   coarse ground, on `cell` squares).
// - Low noise: more than `below` under that ground (multipath, reflections in glass and puddles);
//   the terrain is made from the points above each 2 m column's floor (a few points standing
//   `below` or more under the rest are left out), so such points do not pull it down.
// - Building: within `wallBand` (seen from above) of a wall of the site plan (site_plan.js:
//   standing 1.5 m to 3.5 m above the ground and long and straight enough), from above the ground
//   band up to the wall's height plus `wallTop`.

import { SITE_PLAN_DEFAULTS, groundModel, sitePlan } from './site_plan.js';
import { terrainGrid } from './terrain.js';

const SQUARE = 2;  // m, the columns of the floor and the wall lookup

export const LAS_CLASS = { unclassified: 1, ground: 2, highVegetation: 5, building: 6, noise: 7 };

export const CLASSIFY_DEFAULTS = {
  cell: 0.5,        // m, terrain squares
  groundBand: 0.2,  // m, ground points lie this close to the terrain
  below: 0.5,       // m, points this far under the terrain are noise
  wallBand: 0.3,    // m, building points lie this close to a wall (from above)
  wallTop: 0.5,     // m, and up to this much above its height
};

// points: Float32Array xyz (z up). segments: the site plan's walls, made here when not given.
// {classes: Uint8Array (one LAS class per point), counts: {ground, building, noise, unclassified},
// ground: (x, y) -> the terrain's height there (NaN where unknown)}.
export function classifyPoints(points, options = {}) {
  const o = { ...CLASSIFY_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  const classes = new Uint8Array(count).fill(LAS_CLASS.unclassified);
  const counts = { ground: 0, building: 0, noise: 0, unclassified: count };
  if (!count) return { classes, counts, ground: () => NaN };
  const floor = aboveFloor(points, count, o.below);
  // The coarse ground: the lowest of each 2 m square (reflections under it already left out), not a
  // low quantile, which a square seen mostly on a tall wall would put up on the wall.
  const coarse = groundModel(floor, floor.length / 3, { ...SITE_PLAN_DEFAULTS, groundQuantile: 0 });
  const grid = terrainGrid(floor, floor.length / 3, coarse, { cell: o.cell });
  // The terrain at (x, y): its square, else the coarse ground outside the grid or in its holes.
  const ground = (x, y) => {
    if (grid) {
      const i = Math.floor((x - grid.minX) / grid.cell), j = Math.floor((y - grid.minY) / grid.cell);
      if (i >= 0 && j >= 0 && i < grid.width && j < grid.height) {
        const z = grid.z[j * grid.width + i];
        if (!Number.isNaN(z)) return z;
      }
    }
    return coarse(x, y);
  };
  const walls = wallLookup(o.segments || sitePlan(points).segments, o.wallBand);
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    const g = ground(x, y);
    if (!Number.isFinite(g)) continue;
    let c = LAS_CLASS.unclassified;
    if (Math.abs(z - g) <= o.groundBand) c = LAS_CLASS.ground;
    else if (z < g - o.below) c = LAS_CLASS.noise;
    else if (z > g && walls(x, y, z - g, o.wallTop)) c = LAS_CLASS.building;
    if (c === LAS_CLASS.unclassified) continue;
    classes[p] = c;
    counts.unclassified--;
    counts[c === LAS_CLASS.ground ? 'ground' : c === LAS_CLASS.noise ? 'noise' : 'building']++;
  }
  return { classes, counts, ground };
}

// The points above the floor of their `SQUARE` column: the floor is the lowest point unless at most
// `FLOOR_POINTS` points lie under a vertical gap of `gap` (the highest such gap): points under the
// ground (reflections) are few and stand apart from it, so they do not pull the ground down to
// them, while the ground of a far wall's foot, seen sparsely, is not cut away.
const FLOOR_POINTS = 5;
function aboveFloor(points, count, gap) {
  const columns = new Map();
  for (let p = 0; p < count; p++) {
    const k = Math.floor(points[3 * p] / SQUARE) * 1048576 + Math.floor(points[3 * p + 1] / SQUARE);
    if (!columns.has(k)) columns.set(k, []);
    columns.get(k).push(points[3 * p + 2]);
  }
  const floors = new Map();
  for (const [k, z] of columns) {
    z.sort((a, b) => a - b);
    let floor = z[0];
    for (let a = 1; a <= Math.min(FLOOR_POINTS, z.length - 1); a++) if (z[a] - z[a - 1] >= gap) floor = z[a];
    floors.set(k, floor);
  }
  const kept = [];
  for (let p = 0; p < count; p++) {
    const k = Math.floor(points[3 * p] / SQUARE) * 1048576 + Math.floor(points[3 * p + 1] / SQUARE);
    if (points[3 * p + 2] >= floors.get(k)) kept.push(points[3 * p], points[3 * p + 1], points[3 * p + 2]);
  }
  return Float32Array.from(kept);
}

// Is (x, y) within `band` of a wall, at a height above the ground (`up`) below its top? The walls
// are hashed on 2 m squares, each square listing the walls passing within `band` of it.
function wallLookup(segments, band) {
  const squares = new Map();
  const key = (i, j) => i * 1048576 + j;
  for (const s of segments) {
    const length = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    const steps = Math.max(1, Math.ceil(length / (SQUARE / 2)));
    const seen = new Set();
    for (let k = 0; k <= steps; k++) {
      const x = s.x0 + ((s.x1 - s.x0) * k) / steps, y = s.y0 + ((s.y1 - s.y0) * k) / steps;
      for (let i = Math.floor((x - band) / SQUARE); i <= Math.floor((x + band) / SQUARE); i++) {
        for (let j = Math.floor((y - band) / SQUARE); j <= Math.floor((y + band) / SQUARE); j++) {
          const q = key(i, j);
          if (seen.has(q)) continue;
          seen.add(q);
          if (!squares.has(q)) squares.set(q, []);
          squares.get(q).push(s);
        }
      }
    }
  }
  return (x, y, up, top) => {
    const list = squares.get(key(Math.floor(x / SQUARE), Math.floor(y / SQUARE)));
    if (!list) return false;
    for (const s of list) {
      if (up > (s.height || 0) + top) continue;
      const dx = s.x1 - s.x0, dy = s.y1 - s.y0, l2 = dx * dx + dy * dy;
      const u = l2 ? Math.min(1, Math.max(0, ((x - s.x0) * dx + (y - s.y0) * dy) / l2)) : 0;
      if (Math.hypot(x - s.x0 - u * dx, y - s.y0 - u * dy) <= band) return true;
    }
    return false;
  };
}
