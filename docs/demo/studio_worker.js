// The finishing tools' heavy work off the page's thread (the map can hold millions of points).
//   in:  {tool: 'plan', points: Float32Array (transferred), trajectory: Float64Array [x, y, ...] | null, title}
//   out: {segments, mainDirection, svg, dxf, rooms, openings, floors: [{z, top, segments, rooms, openings, svg, dxf}],
//         storeys: {svg, dxf}}
//        (floors and storeys: a building of several storeys, else [] and null; indoor: the walls of a
//        building of one storey, found as a storey's; rooms: [{name, area, x, y, outline, z, height,
//        storey}] of the building, rooms.js; openings: its doors and windows, openings.js)
//                                                                    the wall plan (site_plan.js, floors.js)
//   in:  {tool: 'replan', walls: [[{x0, y0, x1, y1, z, height}, ...] per storey (one: a building of one storey)], removed: (the same)}
//        names: [[{x, y, name}, ...] per storey] (rooms named by hand), openings: [[{op: 'door' | 'window' | 'unopen', x, y}, ...] per storey]
//   out: as 'plan', of the last building planned with these walls (its rooms, doors and windows found again)
//   in:  {tool: 'stray', points, trajectory: Float64Array [x, y, z, ...] | null, level}
//   out: {flags: Uint8Array}                                         stray points (noise_filter.js)
//   in:  {tool: 'map', points, revision}                              keep the map for the sections
//   in:  {tool: 'floors', revision}   out: {floors: [{z, area, level}]}  a building's floors (floors.js)
//   in:  {tool: 'slice', revision, height, thickness, cell, placed, title}
//   in:  {tool: 'elevation', revision, path: [[x, y], ...], width, cell, title}
//   out: {xyz (map frame, to show), count (cells), svg, dxf} (sections.js); 'map' answers {}
//   in:  {tool: 'terrain', revision, interval (m, 0 = automatic), placed, title}
//   out: {lines: [{level, index, points}] (saved frame), interval, width, height, cell, svg, dxf, asc}
//                                                                    the ground and its contours (terrain.js)
//   in:  {tool: 'volume', revision, polygon: [[x, y], ...] (saved frame), base: 'edge' | 'lowest' | 'height', height, placed, title}
//   out: {fill, cut, net, area, known, maxUp, maxDown, base, range (colour scale), xyz (square centres on the surface, saved frame),
//         baseZ, thickness (per square), csv, svg}                   the volume (volume.js)
//   in:  {tool: 'second', points}                                   keep another map to compare
//   in:  {tool: 'getSecond'}  out: {points}                          a copy of it (a project saves it)
//   in:  {tool: 'designOpen', text}                                 read a design's IFC (ifc_read.js) and keep it
//   out: {elements, types: {IFC type: count}, skipped: {type: count}}
//   in:  {tool: 'design', revision, same, transform | null, placed, tolerance, reach, title}
//   out: {T (the saved frame to the design's), inliers, rms, distance (per map point, m; NaN: not part of
//        the design), summary, csv, designXyz (its triangles, map frame), centres (per element, map frame)}
//   in:  {tool: 'designSummary', tolerance, title} / {tool: 'designPly', tolerance}  of the last comparison
//   in:  {tool: 'diff', revision, threshold, transform | null, placed, title}
//   out: {T, inliers, rms, yaw, counts, removedXyz, addedXyz, objects {removed, added} (map frame),
//         ply, csv, objectsCsv (saved frame)}                         (map_diff.js)
//   in:  {tool: 'las', points (as saved; transferred), placed (the saved frame) | null}
//   out: {bytes (LAS 1.2, each point classed), counts, trees}         (classify.js, poles.js)
//   in:  {tool: 'poles', revision, placed, title}
//   out: {items: [{kind, x, y, z (map frame), height, width, dbh, dbhArc, lean, leanAzimuth,
//         crownBase, crownDiameter, crownArea, crownVolume}], csv (saved frame)}
//                                            poles and trees, and their sizes (poles.js, tree_structure.js)
//   in:  {tool: 'objects', revision}
//   out: {of: Int32Array (each map point's piece, or -1), pieces: [{x, y, ground, top (above it), points}]}
//                                                                 the map's pieces (segments.js)
//   in:  {tool: 'objectsLearn', revision, labels: [[piece, kind], ...], model | null, placed, title}
//   out: {kinds: [{kind, chance, named}] (each piece), model, csv}   learnt from the names, or with
//         the model given when no two kinds are named (boosting.js)
//   in:  {tool: 'merge', points (this map as saved, map frame; transferred), transform, threshold}
//   out: {points (merged, map frame), fromSecond}                     the two maps as one (map_diff.js)
//   or {error} for any.
import { buildingPlans, findFloors, STOREY_DEFAULTS, storeysFiles } from './floors.js';
import { SITE_PLAN_DEFAULTS, groundModel, sitePlan, planSvg, planDxf, topView } from './site_plan.js';
import { STRAY_LEVELS, strayPointsAlongPath } from './noise_filter.js';
import { horizontalSlice, sectionDxf, sectionSvg, thinCells, verticalSection } from './sections.js';
import { changeObjects, compareMaps, compose, diffCsv, diffPly, mergeMaps, objectsCsv, transformCloud } from './map_diff.js';
import { measureVolume, thicknessRange, volumeCsv, volumeSvg } from './volume.js';
import { classifyPoints } from './classify.js';
import { classTrees, findPoles, growCrowns, polesCsv } from './poles.js';
import { measureAll } from './tree_structure.js';
import { FEATURES, piecesCsv, segmentObjects } from './segments.js';
import { predictBoosting, trainBoosting } from './boosting.js';
import { encodeLas } from './map_export.js';
import { readIfc } from './ifc_read.js';
import { compareDesign, designCsv, designPly, designSummary } from './design_diff.js';
import { aboutLocalOrigin, unplacePoint } from './georef.js';
import { contourInterval, contours, contoursDxf, contoursSvg, hillshade, terrainAsc, terrainGrid } from './terrain.js';

// The map kept for the sections, with its ground model once one is needed.
const kept = { revision: -1, points: null, ground: null, terrain: null };
let secondMap = null;  // the other map to compare, as opened
function keptMap(revision) {
  if (kept.revision !== revision || !kept.points) throw new Error('the map changed: try again');
  return kept;
}
// xy of `cells` ([x, y, ...], map frame) moved by `placed` ({yaw, tx, ty, tz}) into the saved
// frame, in 64-bit floats (a projected frame's coordinates are large).
function placeCells(cells, placed) {
  if (!placed) return cells;
  const c = Math.cos(placed.yaw), s = Math.sin(placed.yaw), out = new Float64Array(cells.length);
  for (let k = 0; k < cells.length; k += 2) {
    out[k] = c * cells[k] - s * cells[k + 1] + placed.tx;
    out[k + 1] = s * cells[k] + c * cells[k + 1] + placed.ty;
  }
  return out;
}
function slice(data) {
  const map = keptMap(data.revision);
  if (!map.ground) map.ground = groundModel(map.points, map.points.length / 3, SITE_PLAN_DEFAULTS);
  const xyz = horizontalSlice(map.points, map.points.length / 3, map.ground, data);
  const xy = new Float32Array((xyz.length / 3) * 2);
  for (let p = 0; p < xyz.length / 3; p++) { xy[2 * p] = xyz[3 * p]; xy[2 * p + 1] = xyz[3 * p + 1]; }
  // Thinned in the map frame, then placed: the squares stay the map's.
  const cells = placeCells(thinCells(xy, data.cell), data.placed);
  return {
    xyz, count: cells.length / 2,
    svg: sectionSvg(cells, { cell: data.cell, kind: 'plan', title: data.title }),
    dxf: sectionDxf(cells, { kind: 'plan', z: data.height }),
  };
}
function elevation(data) {
  const map = keptMap(data.revision);
  const { uv, xyz, legs } = verticalSection(map.points, map.points.length / 3, data.path, data);
  // Heights in the saved frame (a ground-control fit shifts them).
  const tz = (data.placed && data.placed.tz) || 0;
  if (tz) for (let k = 1; k < uv.length; k += 2) uv[k] += tz;
  const cells = thinCells(uv, data.cell);
  const marks = [];
  for (let k = 0, s = 0; k + 1 < legs.length; k++) marks.push((s += legs[k]));
  return {
    xyz, count: cells.length / 2, length: legs.reduce((a, b) => a + b, 0),
    svg: sectionSvg(cells, { cell: data.cell, kind: 'elevation', title: data.title, marks }),
    dxf: sectionDxf(cells, { kind: 'elevation' }),
  };
}

// The ground grid and its hillshade, kept per map state and placement: a new interval reuses them.
async function terrain(data) {
  const map = keptMap(data.revision);
  const key = JSON.stringify(data.placed || null);
  if (!map.terrain || map.terrain.key !== key) {
    if (!map.ground) map.ground = groundModel(map.points, map.points.length / 3, SITE_PLAN_DEFAULTS);
    const grid = terrainGrid(map.points, map.points.length / 3, map.ground, { placed: data.placed });
    if (!grid) throw new Error('no ground in the map');
    map.terrain = { key, grid, background: await pngOf(hillshade(grid)) };
  }
  const { grid, background } = map.terrain;
  const interval = data.interval > 0 ? data.interval : contourInterval(grid);
  const lines = contours(grid, interval);
  return {
    lines, interval, width: grid.width, height: grid.height, cell: grid.cell,
    svg: contoursSvg(grid, lines, { interval, title: data.title || '', background }),
    dxf: contoursDxf(lines),
    asc: terrainAsc(grid),
  };
}
// An RGBA image as a PNG data URL ({href}), or null where the worker cannot draw.
async function pngOf(image) {
  if (typeof OffscreenCanvas === 'undefined') return null;
  const canvas = new OffscreenCanvas(image.width, image.height);
  canvas.getContext('2d').putImageData(new ImageData(image.data, image.width, image.height), 0, 0);
  const blob = await canvas.convertToBlob({ type: 'image/png' });
  return { href: new FileReaderSync().readAsDataURL(blob) };
}

function diff(data) {
  const map = keptMap(data.revision);
  if (!secondMap) throw new Error('open a map to compare');
  const r = compareMaps(map.points, secondMap, { threshold: data.threshold, transform: data.transform || undefined });
  if (!r) throw new Error('too few points to align the maps');
  const P = data.placed ? {
    R: [Math.cos(data.placed.yaw), -Math.sin(data.placed.yaw), 0, Math.sin(data.placed.yaw), Math.cos(data.placed.yaw), 0, 0, 0, 1],
    t: [data.placed.tx, data.placed.ty, data.placed.tz || 0],
  } : null;
  const pick = (cloud, flags) => {
    let n = 0;
    for (const f of flags) if (f === 1) n++;
    const out = new Float32Array(n * 3);
    for (let p = 0, k = 0; p < flags.length; p++) if (flags[p] === 1) out.set(cloud.subarray(3 * p, 3 * p + 3), 3 * k++);
    return out;
  };
  // The changes gathered into objects (a car gone, a container set down), each a box.
  const objects = { removed: changeObjects(map.points, r.removed), added: changeObjects(r.aligned, r.added) };
  return {
    T: r.T, inliers: r.inliers, rms: r.rms, yaw: r.yaw, counts: r.counts, objects,
    objectsCsv: objectsCsv(objects.removed, objects.added, { T: P, frame: P ? 'saved (georeferenced)' : 'map' }),
    removedXyz: pick(map.points, r.removed), addedXyz: pick(r.aligned, r.added),
    // The files in the saved frame when georeferenced: the clouds moved, the transform led on into it.
    ply: P ? diffPly(transformCloud(P, map.points), transformCloud(P, r.aligned), r.removed, r.added) : diffPly(map.points, r.aligned, r.removed, r.added),
    csv: diffCsv(P ? { ...r, T: compose(P, r.T) } : r, { threshold: data.threshold, title: data.title, frame: P ? 'saved (georeferenced)' : 'map' }),
  };
}

// The design opened (its elements, ifc_read.js) and the last comparison of the map with it.
let design = null;
function designOpen(data) {
  const r = readIfc(data.text);
  if (!r.elements.length) throw new Error('no element with a body in this IFC');
  design = { elements: r.elements, last: null };
  const types = {};
  for (const e of r.elements) types[e.type] = (types[e.type] || 0) + 1;
  return { elements: r.elements.length, types, skipped: r.skipped };
}
const placedT = (placed) => (placed ? {
  R: [Math.cos(placed.yaw), -Math.sin(placed.yaw), 0, Math.sin(placed.yaw), Math.cos(placed.yaw), 0, 0, 0, 1],
  t: [placed.tx, placed.ty, placed.tz || 0],
} : null);
function inverseT(T) {
  const R = T.R, Rt = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
  return { R: Rt, t: [0, 1, 2].map((r) => -(Rt[3 * r] * T.t[0] + Rt[3 * r + 1] * T.t[1] + Rt[3 * r + 2] * T.t[2])) };
}
function designCompare(data) {
  const map = keptMap(data.revision);
  if (!design) throw new Error('open a design (IFC) first');
  // In the saved frame (georeferenced or not), then onto the design's.
  const P = placedT(data.placed);
  const saved = P ? transformCloud(P, map.points) : map.points;
  const identity = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
  const r = compareDesign(saved, design.elements, { tolerance: data.tolerance, reach: data.reach, transform: data.same ? identity : data.transform || null });
  if (!r) throw new Error('too few walls to align the map to the design');
  design.last = { saved, distance: r.distance, element: r.element };
  // The design in the map's frame, to draw over it; each element's middle, to look at.
  const back = inverseT(P ? compose(r.T, P) : r.T);
  let n = 0;
  for (const e of design.elements) n += e.triangles.length;
  const designXyz = new Float32Array(n), centres = [];
  let o = 0;
  for (const e of design.elements) {
    const t = e.triangles;
    let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
    for (let k = 0; k < t.length; k += 3) {
      const x = t[k], y = t[k + 1], z = t[k + 2];
      x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); z0 = Math.min(z0, z); z1 = Math.max(z1, z);
      designXyz[o++] = back.R[0] * x + back.R[1] * y + back.R[2] * z + back.t[0];
      designXyz[o++] = back.R[3] * x + back.R[4] * y + back.R[5] * z + back.t[1];
      designXyz[o++] = back.R[6] * x + back.R[7] * y + back.R[8] * z + back.t[2];
    }
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2;
    centres.push([back.R[0] * cx + back.R[1] * cy + back.R[2] * cz + back.t[0], back.R[3] * cx + back.R[4] * cy + back.R[5] * cz + back.t[1],
      back.R[6] * cx + back.R[7] * cy + back.R[8] * cz + back.t[2], Math.hypot(x1 - x0, y1 - y0, z1 - z0)]);
  }
  const distance = r.distance.slice();
  return { T: r.T, inliers: r.inliers, rms: r.rms, distance, summary: r.summary, centres, designXyz,
    csv: designCsv(r.summary, { title: data.title, reach: data.reach }) };
}

function volume(data) {
  const map = keptMap(data.revision);
  const v = measureVolume(map.points, map.points.length / 3, data.polygon, { base: data.base, height: data.height, placed: data.placed });
  if (!v) throw new Error('no points inside the area');
  const { grid, base } = v;
  const xyz = [], baseZ = [], thickness = [];
  for (let j = 0; j < grid.height; j++) for (let i = 0; i < grid.width; i++) {
    const s = j * grid.width + i;
    if (Number.isNaN(v.thickness[s])) continue;
    const x = grid.minX + (i + 0.5) * grid.cell, y = grid.minY + (j + 0.5) * grid.cell;
    xyz.push(x, y, grid.z[s]);
    baseZ.push(base.a + base.b * x + base.c * y);
    thickness.push(v.thickness[s]);
  }
  return {
    fill: v.fill, cut: v.cut, net: v.net, area: v.area, known: v.known, maxUp: v.maxUp, maxDown: v.maxDown, base, cell: grid.cell, range: thicknessRange(v.thickness),
    // 64-bit: the saved frame's coordinates may be large (a ground-control fit into a national grid).
    xyz: Float64Array.from(xyz), baseZ: Float32Array.from(baseZ), thickness: Float32Array.from(thickness),
    csv: volumeCsv(v, data.polygon, { title: data.title, frame: data.placed ? 'saved (georeferenced)' : 'map' }), svg: volumeSvg(v, data.polygon, { title: data.title }),
  };
}

// Points of the saved frame moved back by `placed` into the map frame (a Float32Array).
function mapFrame(points, placed) {
  const out = new Float32Array(points.length);
  for (let i = 0; i < points.length; i += 3) out.set(unplacePoint(placed, points[i], points[i + 1], points[i + 2]), i);
  return out;
}

// Poles and trees, found about a local origin (a far opened map) and moved back, with their sizes
// (each one's points: the stem, and a tree's crown grown about it, the ground and walls left out);
// the CSV in the saved frame.
function poles(data) {
  const map = keptMap(data.revision);
  const { points, ox, oy } = aboutLocalOrigin(map.points);
  const classified = classifyPoints(points);
  const found = findPoles(points, { classified, members: true }).items;
  const sizes = measureAll(points, found, growCrowns(points, classified, found), classified);
  const items = found.map(({ members, ...it }, k) => {
    const { stemX, stemY, dbhRms, ...size } = sizes[k];
    return { ...it, ...size, x: it.x + ox, y: it.y + oy };
  });
  return { items, csv: polesCsv(items, { T: data.placed, frame: data.placed ? 'saved (georeferenced)' : 'map', title: data.title || '' }) };
}

// The last building's plan: its points (about their local origin), its floors and picture, to find its
// rooms, doors and windows again in walls edited by hand ('replan').
let lastPlan = null;
async function wallPlan(data) {
  // Made about a local origin, the walls and the picture moved back. A building of several storeys:
  // a plan of each, and all of them in one SVG / DXF; of one storey (a floor under a ceiling over
  // much of the map): its walls as a storey's (floors.js), not a street's.
  const { points, ox, oy } = aboutLocalOrigin(data.points);
  const building = buildingPlans(points, { offset: [ox, oy], trajectory: data.trajectory, title: data.title || '' });
  let background = null;
  const view = topView(points);
  if (view && typeof OffscreenCanvas !== 'undefined') {
    const canvas = new OffscreenCanvas(view.width, view.height);
    canvas.getContext('2d').putImageData(new ImageData(view.data, view.width, view.height), 0, 0);
    const blob = await canvas.convertToBlob({ type: 'image/png' });
    const href = new FileReaderSync().readAsDataURL(blob);
    background = { href, minX: view.minX + ox, minY: view.minY + oy, maxX: view.maxX + ox, maxY: view.maxY + oy };
  }
  const indoor = building.building || building.floors.length;
  lastPlan = indoor ? { points, ox, oy, found: building.found, trajectory: data.trajectory, title: data.title || '', background } : null;
  return planResult(building, building.building ? null : sitePlan(points), ox, oy, data, background);
}
// The plan again with each storey's walls as given (edited): {walls: [[{x0, y0, x1, y1, z, height}, ...] per storey]}.
function replan(data) {
  if (!lastPlan) throw new Error('make the plan first');
  const { points, ox, oy, found, background } = lastPlan;
  const building = buildingPlans(points, { offset: [ox, oy], trajectory: lastPlan.trajectory, title: lastPlan.title, found, walls: data.walls, removed: data.removed, names: data.names, openingEdits: data.openings });
  return planResult(building, null, ox, oy, lastPlan, background);
}
function planResult(building, street, ox, oy, data, background) {
  const plan = building.building ? { segments: building.building.segments, mainDirection: null }
    : street || { segments: building.floors.flatMap((f) => f.segments), mainDirection: null };
  if (street) for (const s of plan.segments) { s.x0 += ox; s.x1 += ox; s.y0 += oy; s.y1 += oy; }
  // The rooms: of the building of one storey, else of every storey (none in a street).
  const rooms = building.building ? building.building.rooms : building.floors.flatMap((f) => f.rooms);
  const openings = building.building ? building.building.openings : building.floors.flatMap((f) => f.openings);
  // A building's walls get dimension lines; a street's keep their length labels.
  const dimensions = building.building ? STOREY_DEFAULTS.dimensions : null;
  return {
    segments: plan.segments,
    mainDirection: plan.mainDirection,
    svg: planSvg(plan.segments, { trajectory: data.trajectory, title: data.title || '', background, rooms, openings, dimensions }),
    dxf: planDxf(plan.segments, { rooms, openings, dimensions }),
    rooms,
    openings,
    indoor: !!building.building,
    z: building.building ? building.building.z : null,
    height: building.building ? building.building.height : null,
    floors: building.floors,
    storeys: building.floors.length ? storeysFiles(building.floors) : null,
  };
}

// The map's pieces, the trees and poles found first as pieces of their own; kept for learning.
let objects = null;
function findObjects(data) {
  const map = keptMap(data.revision);
  const { points, ox, oy } = aboutLocalOrigin(map.points);
  const classified = classifyPoints(points);
  const items = findPoles(points, { classified, members: true }).items;
  const crowns = growCrowns(points, classified, items);
  const { of, pieces } = segmentObjects(points, classified, { owned: items.map((it) => crowns.get(it)) });
  objects = { revision: data.revision, pieces: pieces.map((p) => ({ ...p, x: p.x + ox, y: p.y + oy })) };
  return {
    of,
    pieces: objects.pieces.map((p) => ({ x: p.x, y: p.y, ground: p.ground, top: p.top, points: p.points.length })),
  };
}
// Each piece's kind: named by hand, or guessed by a model learnt from the names (or the model given,
// when fewer than two kinds are named).
function learnObjects(data) {
  if (!objects || objects.revision !== data.revision) throw new Error('map changed: find the objects again');
  const { pieces } = objects;
  const labels = (data.labels || []).filter(([k]) => k >= 0 && k < pieces.length);
  let model = null;
  if (new Set(labels.map(([, kind]) => kind)).size >= 2) {
    model = trainBoosting(labels.map(([k]) => [...pieces[k].features]), labels.map(([, kind]) => kind), { features: FEATURES });
  } else if (data.model) {
    model = data.model;
    if (!Array.isArray(model.features) || model.features.join() !== FEATURES.join()) throw new Error('the model was made for other features');
  } else {
    throw new Error('name pieces of two kinds or more first');
  }
  const named = new Map(labels);
  const kinds = pieces.map((p, k) => {
    if (named.has(k)) return { kind: named.get(k), chance: 1, named: true };
    const { kind, chance } = predictBoosting(model, p.features);
    return { kind, chance, named: false };
  });
  const csv = piecesCsv(pieces.map((p) => ({ x: p.x, y: p.y, ground: p.ground, top: p.top, points: p.points.length })), kinds,
    { T: data.placed, frame: data.placed ? 'saved (georeferenced)' : 'map', title: data.title || '' });
  return { kinds, model, csv };
}

self.onmessage = async ({ data }) => {
  try {
    if (data.tool === 'plan') {
      self.postMessage(await wallPlan(data));
    } else if (data.tool === 'replan') {
      self.postMessage(replan(data));
    } else if (data.tool === 'floors') {
      self.postMessage({ floors: findFloors(keptMap(data.revision).points) });
    } else if (data.tool === 'map') {
      Object.assign(kept, { revision: data.revision, points: data.points, ground: null, terrain: null });
      self.postMessage({});
    } else if (data.tool === 'slice') {
      const r = slice(data);
      self.postMessage(r, [r.xyz.buffer]);
    } else if (data.tool === 'elevation') {
      const r = elevation(data);
      self.postMessage(r, [r.xyz.buffer]);
    } else if (data.tool === 'second') {
      secondMap = data.points;
      self.postMessage({});
    } else if (data.tool === 'getSecond') {
      if (!secondMap) throw new Error('no map to compare');
      const points = secondMap.slice();
      self.postMessage({ points }, [points.buffer]);
    } else if (data.tool === 'designOpen') {
      self.postMessage(designOpen(data));
    } else if (data.tool === 'design') {
      const r = designCompare(data);
      self.postMessage(r, [r.distance.buffer, r.designXyz.buffer]);
    } else if (data.tool === 'designSummary') {
      if (!design || !design.last) throw new Error('compare with the design first');
      const summary = designSummary(design.last.distance, design.last.element, design.elements, data.tolerance);
      self.postMessage({ summary, csv: designCsv(summary, { title: data.title, reach: data.reach }) });
    } else if (data.tool === 'designPly') {
      if (!design || !design.last) throw new Error('compare with the design first');
      const ply = designPly(design.last.saved, design.last.distance, data.tolerance);
      self.postMessage({ ply }, [ply.buffer]);
    } else if (data.tool === 'diff') {
      const r = diff(data);
      self.postMessage(r, [r.removedXyz.buffer, r.addedXyz.buffer, r.ply.buffer]);
    } else if (data.tool === 'las') {
      // Classed in the map frame (the same classes whatever frame the file is saved in: the grids
      // are square to the axes), about a local origin for a far opened map.
      const frame = data.placed ? mapFrame(data.points, data.placed) : aboutLocalOrigin(data.points).points;
      const classified = classifyPoints(frame);
      const trees = classTrees(frame, classified);
      const { classes, counts } = classified;
      const bytes = encodeLas(data.points, 0.001, classes);
      self.postMessage({ bytes, counts, trees }, [bytes.buffer]);
    } else if (data.tool === 'poles') {
      self.postMessage(poles(data));
    } else if (data.tool === 'objects') {
      const r = findObjects(data);
      self.postMessage(r, [r.of.buffer]);
    } else if (data.tool === 'objectsLearn') {
      self.postMessage(learnObjects(data));
    } else if (data.tool === 'merge') {
      if (!secondMap) throw new Error('open a map to compare');
      const r = mergeMaps(data.points, secondMap, data.transform, { threshold: data.threshold });
      self.postMessage(r, [r.points.buffer]);
    } else if (data.tool === 'volume') {
      const r = volume(data);
      self.postMessage(r, [r.xyz.buffer, r.baseZ.buffer, r.thickness.buffer]);
    } else if (data.tool === 'terrain') {
      self.postMessage(await terrain(data));
    } else if (data.tool === 'stray') {
      const flags = strayPointsAlongPath(data.points, data.points.length / 3, data.trajectory, STRAY_LEVELS[data.level]);
      self.postMessage({ flags }, [flags.buffer]);
    } else {
      throw new Error(`unknown tool ${data.tool}`);
    }
  } catch (e) {
    self.postMessage({ error: e.message });
  }
};
