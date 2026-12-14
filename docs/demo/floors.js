// The floors of a building of several storeys, and a wall plan of each (site_plan.js on the points
// of that storey). Pure JavaScript: web/floors_check.mjs runs it in Node.
//
// A floor is a level surface facing up (in a `cell` column, the points at a height with nothing in
// the `free` above it and almost nothing up to `clear`) under a ceiling (a surface facing down 2 m
// to 6 m above), over at least `minArea` (and `minShare` of the largest floor), whose ceiling is
// level (`level` of its columns see it within a bin of the same height). So open ground, a street
// beside the building or the ground under a tree (its crown is not level) is not a floor, nor is a
// table top (too small), a slab's underside (the floor above it is too close) or a stair landing
// (too close to a floor: storeys at least `minStorey` apart). A storey holds the points from just
// under its floor (`below`) to just under the next floor's.

import { sitePlan, planSvg, planDxf } from './site_plan.js';
import { findRooms, nameRooms } from './rooms.js';
import { findOpenings, editOpenings } from './openings.js';

export const FLOOR_DEFAULTS = {
  cell: 0.5,        // m, columns
  bin: 0.1,         // m, heights
  free: 0.5,        // m, nothing above a surface facing up...
  clear: 1.0,       // m, and up to here...
  clutter: 2,       // ...only this many bins (a table, a person)
  minArea: 25,      // m²
  minShare: 0.1,    // of the largest floor
  minStorey: 2.2,   // m between floors
  ceilingFrom: 2.0, // m above a floor, a ceiling...
  ceilingTo: 6.0,   // ...up to here
  level: 0.5,       // share of a floor's columns that see its ceiling at one height
  below: 0.3,       // m, a storey starts this far under its floor
  layer: 0.25,      // m, a floor's points from this far under the top of its surface give its height
};

const key = (i, j) => i * 1048576 + j;

// points: xyz (z up). [{z, area (m²), level (share), ceiling (its most common height, m)}] from the
// lowest; fewer than two: one storey.
export function findFloors(points, options = {}) {
  const o = { ...FLOOR_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  // Each column's occupied height bins.
  const columns = new Map();
  let zMin = Infinity;
  for (let p = 0; p < count; p++) {
    const z = points[3 * p + 2];
    if (Number.isFinite(z) && z < zMin) zMin = z;
  }
  if (!Number.isFinite(zMin)) return [];
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    const k = key(Math.floor(x / o.cell), Math.floor(y / o.cell));
    let bins = columns.get(k);
    if (!bins) { bins = new Set(); columns.set(k, bins); }
    bins.add(Math.floor((z - zMin) / o.bin));
  }
  const clearBins = Math.round(o.clear / o.bin), freeBins = Math.round(o.free / o.bin);
  const from = Math.round(o.ceilingFrom / o.bin), to = Math.round(o.ceilingTo / o.bin);
  const area = o.cell * o.cell;
  // Per column, its floors: surfaces facing up, with the ceiling over each (the lowest surface
  // facing down from..to bins above). The area of floors per height bin.
  const floorsOf = new Map();
  const histogram = new Map();
  for (const [k, set] of columns) {
    const bins = [...set].sort((a, b) => a - b);
    const downs = bins.filter((b, n) => {
      let below = 0;
      for (let m = n - 1; m >= 0 && bins[m] >= b - clearBins; m--) below++;
      return below <= o.clutter && !set.has(b - 1);
    });
    const found = [];
    for (let n = 0; n < bins.length; n++) {
      const b = bins[n];
      let near = 0, above = 0;
      for (let m = n + 1; m < bins.length && bins[m] <= b + clearBins; m++) (bins[m] <= b + freeBins ? near++ : above++);
      if (near || above > o.clutter) continue;
      const ceiling = downs.find((d) => d >= b + from && d <= b + to);
      if (ceiling === undefined) continue;
      found.push([b, ceiling]);
      histogram.set(b, (histogram.get(b) || 0) + area);
    }
    if (found.length) floorsOf.set(k, found);
  }
  // Peaks of the floor area (summed over three bins), the largest first, at least minStorey apart.
  const smooth = (b) => (histogram.get(b - 1) || 0) + (histogram.get(b) || 0) + (histogram.get(b + 1) || 0);
  const candidates = [...histogram.keys()].map((b) => ({ b, area: smooth(b) }))
    .filter((c) => c.area >= smooth(c.b - 1) && c.area >= smooth(c.b + 1) && c.area >= o.minArea)
    .sort((a, b) => b.area - a.area);
  const apart = Math.round(o.minStorey / o.bin);
  const floors = [];
  for (const c of candidates) {
    if (floors.some((f) => Math.abs(f.b - c.b) < apart)) continue;
    // Its columns, its height (weighted), and whether its ceiling is level.
    const ceilings = new Map(), cells = [];
    let on = 0, sum = 0, weight = 0;
    for (const [k, found] of floorsOf) {
      const at = found.filter(([b]) => Math.abs(b - c.b) <= 1);
      if (!at.length) continue;
      on++;
      cells.push(k);
      for (const [b, ceiling] of at) {
        sum += b * (histogram.get(b) || 0);
        weight += histogram.get(b) || 0;
        ceilings.set(ceiling, (ceilings.get(ceiling) || 0) + 1);
      }
    }
    let best = 0, ceiling = 0;
    for (const b of ceilings.keys()) {
      const n = (ceilings.get(b - 1) || 0) + ceilings.get(b) + (ceilings.get(b + 1) || 0);
      if (n > best || (n === best && b < ceiling)) { best = n; ceiling = b; }
    }
    if (!on || best / on < o.level) continue;
    floors.push({ b: c.b, area: c.area, level: best / on, z: zMin + ((weight ? sum / weight : c.b) + 0.5) * o.bin,
      ceiling: zMin + (ceiling + 0.5) * o.bin, cells, share: cells.length / columns.size });
  }
  const largest = Math.max(0, ...floors.map((f) => f.area));
  const kept = floors.filter((f) => f.area >= o.minShare * largest).sort((a, b) => a.z - b.z);
  // Each floor's height: the median of its points (in its columns, from `layer` under the top of its
  // surface up to a bin over it), not the top of the surface (a scanner's noise makes it thick).
  const at = new Map();
  kept.forEach((f, n) => { for (const k of f.cells) if (!at.has(k)) at.set(k, []); for (const k of f.cells) at.get(k).push(n); });
  const counts = kept.map(() => new Uint32Array(Math.round((o.layer + o.bin) * 100) + 1));
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    const list = at.get(key(Math.floor(x / o.cell), Math.floor(y / o.cell)));
    if (!list) continue;
    for (const n of list) {
      const c = Math.round((z - (kept[n].z + o.bin / 2 - o.layer)) * 100);
      if (c >= 0 && c < counts[n].length) counts[n][c]++;
    }
  }
  kept.forEach((f, n) => {
    const total = counts[n].reduce((a, b) => a + b, 0);
    let seen = 0;
    for (let c = 0; c < counts[n].length && total; c++) {
      seen += counts[n][c];
      if (seen * 2 >= total) { f.z = f.z + o.bin / 2 - o.layer + c / 100; break; }
    }
  });
  return kept
    .map(({ z, area, level, ceiling, cells, share }) => (o.withCells ? { z, area, level, ceiling, cells, share } : { z, area, level, ceiling, share }));
}

// A wall plan per storey of a building of two storeys or more: [{z (floor), top (the next floor,
// or Infinity), segments, svg, dxf}], else []. options.title names the files.
// The wall bands of a storey `height` high (floor to ceiling): two bands from 1.2 m up to 0.3 m under
// the ceiling, the street's in a hall.
export function wallBands(height) {
  if (!(height > 0) || height >= 3.8) return {};
  const bandHeight = Math.max(0.25, (height - 0.3 - 1.2) / 2);
  return { bands: [1.2, 1.2 + bandHeight], bandHeight };
}

// A storey's walls: shorter ones than a street's (a room's, a corridor's end), and only where its
// floor is (or `inside` from it): not the trees and houses seen through its windows.
// A wall off the building's two directions (by more than `squareDeg`) is kept only from
// `slantedLength` (a short one is mostly a stair's flight, a cupboard or a desk). Its plan gives the
// walls from `dimensions` m long a dimension line.
// A map with one floor is a building of one storey (not a street) when that floor, under its ceiling,
// is at least `buildingShare` of the map's columns.
export const STOREY_DEFAULTS = { minLength: 2.0, inside: 1.0, insideShare: 0.5, squareDeg: 8, slantedLength: 4.0, buildingShare: 0.1,
  dimensions: 1.0 };

// The cells of a floor (keys of `cell` squares) and those within `reach` of them.
function grownCells(cells, cell, reach) {
  const r = Math.ceil(reach / cell), out = new Set();
  for (const k of cells) {
    const i = Math.round(k / 1048576), j = k - i * 1048576;
    for (let di = -r; di <= r; di++) for (let dj = -r; dj <= r; dj++) if (di * di + dj * dj <= r * r) out.add(key(i + di, j + dj));
  }
  return out;
}
function square(s, main, deg) {
  const a = Math.atan2(s.y1 - s.y0, s.x1 - s.x0) - main;
  const q = Math.PI / 2, off = Math.abs(((a % q) + q + q / 2) % q - q / 2);
  return off <= deg * Math.PI / 180;
}
function onFloor(s, area, cell, share) {
  const length = Math.hypot(s.x1 - s.x0, s.y1 - s.y0), n = Math.max(2, Math.ceil(length / 0.25));
  let on = 0;
  for (let k = 0; k <= n; k++) {
    const x = s.x0 + (s.x1 - s.x0) * k / n, y = s.y0 + (s.y1 - s.y0) * k / n;
    if (area.has(key(Math.floor(x / cell), Math.floor(y / cell)))) on++;
  }
  return on >= share * (n + 1);
}

// A building's plans: {floors: a plan per storey (two storeys or more, else []), building: the plan
// of a building of one storey (else null)}.
// found: the floors (findFloors with their cells), when already found for these points; walls: each
// storey's walls (in the plans' frame: moved by `offset`) in place of the ones found (a plan edited by
// hand): its rooms, doors and windows are found again in them; removed: each storey's walls taken away
// by hand (what stands there then parts no rooms). The floors found are kept on the result.
export function buildingPlans(points, options = {}) {
  const o = { ...FLOOR_DEFAULTS, ...STOREY_DEFAULTS, ...options };
  const floors = options.found || findFloors(points, { ...o, withCells: true });
  if (floors.length === 1 && floors[0].share >= o.buildingShare) {
    const [plan] = storeyPlans(points, floors, o, options);
    return { floors: [], building: plan, found: floors };
  }
  return { floors: floors.length < 2 ? [] : storeyPlans(points, floors, o, options), building: null, found: floors };
}
export const floorPlans = (points, options = {}) => buildingPlans(points, options).floors;

function storeyPlans(points, floors, o, options) {
  const count = Math.floor(points.length / 3);
  const plans = floors.map((f, k) => {
    const lo = f.z - o.below, hi = k + 1 < floors.length ? floors[k + 1].z - o.below : Infinity;
    let n = 0;
    for (let p = 0; p < count; p++) if (points[3 * p + 2] >= lo && points[3 * p + 2] < hi) n++;
    const slice = new Float32Array(n * 3);
    for (let p = 0, m = 0; p < count; p++) {
      const z = points[3 * p + 2];
      if (z >= lo && z < hi) { slice[m++] = points[3 * p]; slice[m++] = points[3 * p + 1]; slice[m++] = z; }
    }
    // The walls are looked for between the furniture and the ceiling: in a low storey (a basement
    // 2.2 m high) the street's bands (1.5 m to 3.5 m above the ground) would be in its ceiling.
    const [ox, oy] = options.offset || [0, 0];
    let walls;
    if (options.walls) {
      // Given (edited by hand), in the plans' frame.
      walls = (options.walls[k] || []).map((s) => ({ ...s, x0: s.x0 - ox, x1: s.x1 - ox, y0: s.y0 - oy, y1: s.y1 - oy,
        length: Math.hypot(s.x1 - s.x0, s.y1 - s.y0) }));
    } else {
      const plan = sitePlan(slice, { minLength: o.minLength, ...wallBands(f.ceiling - f.z), ...(options.sitePlan || {}) });
      const area = grownCells(f.cells, o.cell, o.inside);
      // Each wall stands on this floor (moved by `offset`, the points' local origin).
      walls = plan.segments.filter((s) => onFloor(s, area, o.cell, o.insideShare) &&
        (Math.hypot(s.x1 - s.x0, s.y1 - s.y0) >= o.slantedLength || square(s, plan.mainDirection, o.squareDeg)));
    }
    const segments = walls.map((s) => ({ ...s, x0: s.x0 + ox, x1: s.x1 + ox, y0: s.y0 + oy, y1: s.y1 + oy, z: f.z, storey: k }));
    // Its rooms: the floor split by these walls (rooms.js), named 1, 2, ... from the largest.
    // Walls removed by hand (options.removed, per storey, in the plans' frame) no longer part rooms.
    const removed = options.removed && options.removed[k] ? options.removed[k].map((w) => ({ x0: w.x0 - ox, y0: w.y0 - oy, x1: w.x1 - ox, y1: w.y1 - oy })) : null;
    const rooms = findRooms(slice, f.z, walls, f.cells, o.cell, { ...options.rooms, removed }).map((r, n) => ({
      name: String(n + 1), area: r.area, x: r.x + ox, y: r.y + oy, outline: r.outline.map(([x, y]) => [x + ox, y + oy]),
      z: f.z, height: r.height ?? (Number.isFinite(f.ceiling) ? Math.round((f.ceiling - f.z) * 100) / 100 : null), storey: k }));
    // Named by hand (options.names, per storey: [{x, y, name}] in the plans' frame).
    nameRooms(rooms, options.names && options.names[k]);
    // Its doors and windows: the openings in these walls (openings.js).
    const openings = findOpenings(slice, walls, f.z, f.ceiling, { floorCells: f.cells, floorCell: o.cell, ...options.openings }).map((op) => ({
      ...op, x0: op.x0 + ox, x1: op.x1 + ox, y0: op.y0 + oy, y1: op.y1 + oy, z: f.z, storey: k }));
    // Put in or taken away by hand (options.openingEdits, per storey, in the plans' frame).
    const edited = options.openingEdits && options.openingEdits[k] && options.openingEdits[k].length
      ? editOpenings(openings, segments, options.openingEdits[k], f.z, f.ceiling) : openings;
    const title = `${options.title || 'wall plan'}: storey ${k + 1} (floor at ${f.z.toFixed(2)} m)`;
    return { z: f.z, top: k + 1 < floors.length ? floors[k + 1].z : Infinity, height: Number.isFinite(f.ceiling) ? f.ceiling - f.z : null,
      segments, rooms, openings: edited, title };
  });
  // Every storey drawn over the walls of all of them: one scale, one place on the page.
  const extent = { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity };
  for (const s of plans.flatMap((p) => p.segments)) {
    extent.minX = Math.min(extent.minX, s.x0, s.x1); extent.maxX = Math.max(extent.maxX, s.x0, s.x1);
    extent.minY = Math.min(extent.minY, s.y0, s.y1); extent.maxY = Math.max(extent.maxY, s.y0, s.y1);
  }
  return plans.map(({ title, ...p }) => ({ ...p,
    svg: planSvg(p.segments, { title, rooms: p.rooms, openings: p.openings, trajectory: options.trajectory || null, extent: Number.isFinite(extent.minX) ? extent : null,
      dimensions: o.dimensions }),
    dxf: planDxf(p.segments, { rooms: p.rooms, openings: p.openings, dimensions: o.dimensions }) }));
}

// All the storeys in one: an SVG of their plans side by side (the lowest first), and a DXF with a
// layer per storey (WALLS_1, ...), each wall at its floor's height.
export function storeysFiles(plans, { dimensions = STOREY_DEFAULTS.dimensions } = {}) {
  const sizes = plans.map((p) => {
    const m = p.svg.match(/width="(\d+)" height="(\d+)"/);
    return m ? [Number(m[1]), Number(m[2])] : [800, 600];
  });
  const gap = 20, width = sizes.reduce((sum, [w]) => sum + w + gap, -gap), height = Math.max(...sizes.map(([, h]) => h));
  let x = 0;
  const parts = plans.map((p, k) => {
    const inner = p.svg.replace(/^<svg /, `<svg x="${x}" y="0" `);
    x += sizes[k][0] + gap;
    return inner;
  });
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}" viewBox="0 0 ${width} ${height}">` +
    `<rect width="${width}" height="${height}" fill="#fff"/>${parts.join('')}</svg>`;
  const dxf = planDxf(plans.flatMap((p) => p.segments), { layer: (s) => `WALLS_${s.storey + 1}`, stacked: true,
    rooms: plans.flatMap((p) => p.rooms || []), roomLayer: (r) => `ROOMS_${r.storey + 1}`,
    openings: plans.flatMap((p) => p.openings || []), openingLayer: (op) => `${op.kind === 'door' ? 'DOORS' : 'WINDOWS'}_${op.storey + 1}`,
    dimensions, dimensionLayer: (s) => `DIMENSIONS_${s.storey + 1}` });
  return { svg, dxf };
}
