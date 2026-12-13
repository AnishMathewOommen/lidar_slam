// Checks the floors and per-storey wall plans (docs/demo/floors.js) on a made-up two-storey
// building beside a sloping street with a tree: two floors found at their heights (not the street,
// the tree's shade or a table top); each storey's plan holds the outer walls and its own inner wall,
// not the other storey's, its rooms (rooms.js) with their areas, its door and window
// (openings.js); a one-storey hall and the street alone give no storeys.
//
//   node web/floors_check.mjs
import assert from 'node:assert/strict';
import { buildingPlans, findFloors, floorPlans, storeysFiles } from '../docs/demo/floors.js';
import { wallsIfc } from '../docs/demo/ifc.js';
import { roomsCsv } from '../docs/demo/rooms.js';
import { findOpenings } from '../docs/demo/openings.js';

let seed = 11;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
function scene({ storeys = 2, street = true, H = 2.8, building = true } = {}) {
  const pts = [];
  const add = (x, y, z) => pts.push(x + 0.01 * (random() - 0.5), y + 0.01 * (random() - 0.5), z + 0.01 * (random() - 0.5));
  const SLAB = 0.3, W = 20, D = 12;
  const top = storeys * (H + SLAB) - SLAB;
  // Floors and ceilings of each storey.
  for (let s = 0; s < (building ? storeys : 0); s++) {
    const floor = s * (H + SLAB);
    for (let x = 0.1; x < W; x += 0.1) for (let y = 0.1; y < D; y += 0.1) { add(x, y, floor); add(x, y, floor + H); }
  }
  // Walls, a point every 5 cm (finer than the openings' 10 cm squares). Outer walls, full height
  // (a window 2 m wide, 0.9 m to 2.1 m up, in the ground floor's at y = 0).
  const window = (x, z) => x > 3 && x < 5 && z > 0.9 && z < 2.1;
  for (let z = 0; z < (building ? top : 0); z += 0.05) {
    for (let x = 0; x <= W; x += 0.05) { if (!window(x, z)) add(x, 0, z); add(x, D, z); }
    for (let y = 0; y <= D; y += 0.05) { add(0, y, z); add(W, y, z); }
  }
  // A window whose glass was seen (the wall's points go on over it) in the ground floor's wall at
  // y = 12, x 12-14 m, 1 m to 2 m up, with a light well 0.6 m outside, seen through it.
  if (building) for (let x = 12; x <= 14; x += 0.05) for (let z = 1; z <= 2; z += 0.05) add(x, D + 0.6, z);
  // Inner walls: across at x = 8 on the ground floor, along at y = 6 upstairs.
  // (A door 0.8 m wide, 2 m high, in the one at x = 8.)
  if (building) for (let z = 0; z < H; z += 0.05) for (let y = 0; y <= D; y += 0.05) if (Math.abs(y - 6) > 0.4 || z > 2) add(8, y, z);
  if (storeys > 1) for (let z = H + SLAB; z < 2 * H + SLAB; z += 0.05) for (let x = 0; x <= W; x += 0.05) add(x, 6, z);
  // A table on the ground floor (1.6 m x 0.8 m at 0.75 m).
  if (building) for (let x = 14; x < 15.6; x += 0.05) for (let y = 3; y < 3.8; y += 0.05) add(x, y, 0.75);
  if (street) {
    // The street: 40 m x 30 m sloping 3 m down, beside the building.
    for (let x = -10; x < 30; x += 0.15) for (let y = -32; y < -2; y += 0.15) add(x, y, -0.075 * (x + 10));
    // A tree on it: trunk and crown.
    for (let z = 0; z < 4; z += 0.05) for (let a = 0; a < 6.3; a += 0.4) add(5 + 0.2 * Math.cos(a), -15 + 0.2 * Math.sin(a), z);
    for (let k = 0; k < 5000; k++) {
      const u = random() * 2 * Math.PI, v = Math.acos(2 * random() - 1), r = 2.5 * Math.cbrt(random());
      add(5 + r * Math.sin(v) * Math.cos(u), -15 + r * Math.sin(v) * Math.sin(u), 6 + r * Math.cos(v));
    }
  }
  return Float32Array.from(pts);
}

const points = scene();
const floors = findFloors(points);
assert.equal(floors.length, 2, `two floors: ${JSON.stringify(floors)}`);
assert.ok(Math.abs(floors[0].z - 0) < 0.1 && Math.abs(floors[1].z - 3.1) < 0.1, `floor heights ${floors.map((f) => f.z.toFixed(2))}`);
assert.ok(floors.every((f) => f.level > 0.9), 'both under a level ceiling');

const plans = floorPlans(points, { title: 'test' });
assert.equal(plans.length, 2);
const has = (segments, fn) => segments.some(fn);
const across = (s) => Math.abs(s.x0 - 8) < 0.3 && Math.abs(s.x1 - 8) < 0.3 && Math.hypot(s.x1 - s.x0, s.y1 - s.y0) > 8;
const along = (s) => Math.abs(s.y0 - 6) < 0.3 && Math.abs(s.y1 - 6) < 0.3 && Math.hypot(s.x1 - s.x0, s.y1 - s.y0) > 15;
const outer = (s) => (Math.abs(s.y0) < 0.3 && Math.abs(s.y1) < 0.3) || (Math.abs(s.y0 - 12) < 0.3 && Math.abs(s.y1 - 12) < 0.3);
for (const [k, plan] of plans.entries()) {
  assert.ok(plan.segments.filter(outer).length >= 2, `storey ${k + 1}: the outer walls`);
  assert.equal(has(plan.segments, across), k === 0, `storey ${k + 1}: the wall at x = 8 only downstairs`);
  assert.equal(has(plan.segments, along), k === 1, `storey ${k + 1}: the wall at y = 6 only upstairs`);
  assert.ok(plan.segments.every((s) => s.z === plan.z), 'walls stand on their floor');
  assert.ok(plan.svg.includes('<svg') && plan.svg.includes(`storey ${k + 1}`), 'SVG titled by storey');
  assert.ok(plan.dxf.includes('LINE'), 'DXF');
}
assert.equal(plans[0].top, plans[1].z);
const viewBox = (svg) => svg.match(/viewBox="([^"]+)"/)[1];
assert.equal(viewBox(plans[0].svg), viewBox(plans[1].svg), 'the storeys at one scale');
assert.equal(plans[1].top, Infinity);

// All storeys in one: the SVGs side by side, a DXF layer per storey at its height.
const both = storeysFiles(plans);
assert.equal((both.svg.match(/<svg /g) || []).length, 3, 'one SVG holding both');
assert.ok(both.svg.includes('storey 1') && both.svg.includes('storey 2'));
assert.ok(both.dxf.includes('WALLS_1') && both.dxf.includes('WALLS_2'), 'a layer each');
assert.ok(both.dxf.includes(`\n30\n${Math.round(plans[1].z * 1000) / 1000}\n`), 'upstairs at its height');

// Moved by an offset (a far map found about a local origin).
const moved = floorPlans(points, { offset: [1000, 2000] });
assert.ok(Math.abs(moved[0].segments[0].x0 - plans[0].segments[0].x0 - 1000) < 1e-6 &&
  Math.abs(moved[0].segments[0].y1 - plans[0].segments[0].y1 - 2000) < 1e-6, 'offset');

// IFC: a storey each, at its floor's height, holding its own walls.
const all = plans.flatMap((p) => p.segments);
const ifc = wallsIfc(all, { storeys: plans.map((p) => p.z) });
const storeyLines = ifc.split('\n').filter((l) => l.includes('IFCBUILDINGSTOREY('));
assert.equal(storeyLines.length, 2, 'two IfcBuildingStorey');
assert.ok(storeyLines[1].includes("'Storey 2'") && storeyLines[1].includes(`,${plans[1].z.toFixed(4).replace(/0+$/, '')})`), storeyLines[1]);
const contained = ifc.split('\n').filter((l) => l.includes('IFCRELCONTAINEDINSPATIALSTRUCTURE('));
assert.equal(contained.length, 2, 'walls in each storey');
const wallCount = (l) => l.match(/\(([^()]*)\),#\d+\);$/)[1].split(',').length;
assert.deepEqual(contained.map(wallCount), plans.map((p) => p.segments.length));
assert.equal(wallsIfc(all).split('\n').filter((l) => l.includes('IFCBUILDINGSTOREY(')).length, 1, 'one storey without storeys');

// A low ground floor (2.2 m to its ceiling, a basement): its walls are still found (wall bands
// under its ceiling, not the street's 1.5 m to 3.5 m).
const low = floorPlans(scene({ H: 2.2 }));
assert.equal(low.length, 2, 'two floors with a low ground floor');
assert.ok(Math.abs(low[0].segments.length - plans[0].segments.length) <= 1 && has(low[0].segments, across), `the low storey's walls (${low[0].segments.length})`);

// One storey, and the street alone: no storeys to choose.
assert.equal(floorPlans(scene({ storeys: 1 })).length, 0, 'one storey');
assert.ok(findFloors(scene({ storeys: 1 })).length === 1, 'the hall\'s floor');
assert.equal(findFloors(new Float32Array(0)).length, 0);

// A building of one storey (a basement 2.3 m high, with the street beside it): its plan found as a
// storey's (the street's wall bands would be in its ceiling); the street alone is not a building.
const hall = buildingPlans(scene({ storeys: 1, H: 2.3 }));
assert.ok(hall.building && hall.floors.length === 0, 'a building of one storey');
assert.ok(hall.building.segments.filter(outer).length >= 2 && has(hall.building.segments, across), `its walls (${hall.building.segments.length})`);
assert.ok(Math.abs(hall.building.z) < 0.03, `its floor at ${hall.building.z.toFixed(3)} m`);
const street = buildingPlans(scene({ building: false }));
assert.ok(!street.building && street.floors.length === 0, 'a street is no building');
// Rooms: the inner wall parts each storey in two (through the door downstairs), each named with
// its area (to the walls' faces, a little less than between their lines).
const areas = (plan) => plan.rooms.map((r) => r.area);
const near = (a, b, tol) => Math.abs(a - b) <= tol * b;
assert.equal(plans[0].rooms.length, 2, `two rooms downstairs: ${areas(plans[0])}`);
assert.ok(near(plans[0].rooms[0].area, 144, 0.04) && near(plans[0].rooms[1].area, 96, 0.04), `downstairs 144 and 96 m²: ${areas(plans[0])}`);
assert.ok(plans[0].rooms[0].x > 8 && plans[0].rooms[1].x < 8, 'each named inside it');
assert.equal(plans[1].rooms.length, 2, `two rooms upstairs: ${areas(plans[1])}`);
assert.ok(plans[1].rooms.every((r) => near(r.area, 120, 0.04)), `upstairs 120 m² each: ${areas(plans[1])}`);
assert.ok(plans.every((p, k) => p.rooms.every((r) => r.storey === k && r.z === p.z && r.height > 2.5 && r.height < 3)), 'rooms know their storey');
for (const r of plans[0].rooms) {
  let a = 0;
  for (let i = 0; i < r.outline.length; i++) {
    const [x0, y0] = r.outline[i], [x1, y1] = r.outline[(i + 1) % r.outline.length];
    a += x0 * y1 - x1 * y0;
  }
  assert.ok(near(a / 2, r.area, 0.03), `its outline holds its area (${(a / 2).toFixed(1)} / ${r.area.toFixed(1)} m²)`);
}
assert.ok(/<polygon /.test(plans[0].svg) && plans[0].svg.includes(`${plans[0].rooms[0].area.toFixed(1)} m²`), 'rooms drawn and named on the plan');
assert.ok(plans[0].dxf.includes('POLYLINE') && plans[0].dxf.includes('ROOMS_NAMES'), 'rooms in the DXF');
assert.ok(both.dxf.includes('ROOMS_2'), 'a room layer per storey');
const csv = roomsCsv(plans.flatMap((p) => p.rooms)).trim().split('\n');
assert.equal(csv[0], 'storey,room,area_m2,height_m,floor_z,x,y');
assert.equal(csv[1].split(',')[3], plans[0].rooms[0].height.toFixed(2), 'its height in the CSV');
// Each room's height: floor to the ceiling over it; on the plan under its area. Every wall from 1 m
// long has a dimension line (a line and two ticks, its length), in the SVG and on its storey's DXF layer.
assert.ok(plans.every((p) => p.rooms.every((r) => Math.abs(r.height - 2.8) < 0.05)), `rooms 2.8 m high: ${plans.map((p) => p.rooms.map((r) => r.height))}`);
assert.ok(plans[0].svg.includes(`h ${plans[0].rooms[0].height.toFixed(2)} m`), 'the height on the plan');
const dimmed = plans[0].segments.filter((w) => Math.hypot(w.x1 - w.x0, w.y1 - w.y0) >= 1);
for (const w of dimmed) assert.ok(plans[0].svg.includes(`>${Math.hypot(w.x1 - w.x0, w.y1 - w.y0).toFixed(2)} m</text>`), 'a wall dimensioned');
assert.equal((plans[0].dxf.match(/\nDIMENSIONS\n/g) || []).length, dimmed.length * 4, 'line, two ticks and text per wall in the DXF');
assert.ok(both.dxf.includes('\nDIMENSIONS_2\n'), 'a dimension layer per storey');
assert.equal(csv.length, 5);
assert.ok(csv[3].startsWith('2,1,'), csv[3]);
// Doors and windows (openings.js): the door in the wall at x = 8 and the window downstairs, on the
// plan, in the DXF and in the IFC (voiding their walls); none upstairs.
const [door, win] = ['door', 'window'].map((kind) => plans[0].openings.filter((op) => op.kind === kind));
assert.equal(door.length, 1, `one door: ${JSON.stringify(plans[0].openings)}`);
assert.ok(Math.abs(door[0].x0 - 8) < 0.15 && Math.abs((door[0].y0 + door[0].y1) / 2 - 6) < 0.15 &&
  Math.abs(door[0].width - 0.8) < 0.25 && Math.abs(door[0].top - 2) < 0.15 && door[0].bottom === plans[0].z, `the door: ${JSON.stringify(door[0])}`);
assert.equal(win.length, 2, `two windows: ${JSON.stringify(win)}`);
win.sort((a, b) => a.y0 - b.y0);
const glazed = win[1];
assert.ok(Math.abs((glazed.x0 + glazed.x1) / 2 - 13) < 0.3 && Math.abs(glazed.y0 - 12) < 0.15 && Math.abs(glazed.width - 2) <= 0.6 &&
  Math.abs(glazed.bottom - 1) <= 0.35 && Math.abs(glazed.top - 2) <= 0.35, `the window seen through (a little larger: what was seen through it, grown): ${JSON.stringify(glazed)}`);
assert.ok(Math.abs((win[0].x0 + win[0].x1) / 2 - 4) < 0.15 && Math.abs(win[0].y0) < 0.15 && Math.abs(win[0].width - 2) < 0.25 &&
  Math.abs(win[0].bottom - 0.9) < 0.15 && Math.abs(win[0].top - 2.1) < 0.15, `the window: ${JSON.stringify(win[0])}`);
assert.equal(plans[1].openings.length, 0, `none upstairs: ${JSON.stringify(plans[1].openings)}`);
assert.ok(plans[0].svg.includes('stroke="#92400e"') && plans[0].svg.includes('stroke="#1d4ed8"'), 'drawn on the plan');
assert.ok(plans[0].dxf.includes('\nDOORS\n') && plans[0].dxf.includes('\nWINDOWS\n') && both.dxf.includes('\nDOORS_1\n'), 'in the DXF');
const ifcOpen = wallsIfc(all, { storeys: plans.map((p) => p.z), openings: plans.flatMap((p) => p.openings) });
// (The window parts the wall's line, so it lies between two walls: there alone, voiding none.)
assert.equal(win[0].wall, -1, 'the window between two walls');
assert.equal((ifcOpen.match(/IFCOPENINGELEMENT\(/g) || []).length, 2, 'an opening in the walls the door and the glazed window are in');
assert.equal((ifcOpen.match(/IFCRELVOIDSELEMENT\(/g) || []).length, 2, 'voiding them');
assert.ok(/IFCDOOR\(/.test(ifcOpen) && (ifcOpen.match(/IFCWINDOW\(/g) || []).length === 2 && (ifcOpen.match(/IFCRELFILLSELEMENT\(/g) || []).length === 2, 'a door and a window filling them, and the other window');
assert.ok(ifcOpen.split('\n').some((l) => l.includes('IFCRELCONTAINEDINSPATIALSTRUCTURE(') && (l.match(/#\d+/g) || []).length === plans[0].segments.length + 5), 'all three in the storey');  // itself, the walls, the three, the storey
const ids = new Set([...ifcOpen.matchAll(/^#(\d+)=/gm)].map((m) => Number(m[1])));
assert.ok([...ifcOpen.matchAll(/#(\d+)/g)].every((m) => ids.has(Number(m[1]))), 'every reference defined');

const ifcRooms = wallsIfc(all, { storeys: plans.map((p) => p.z), rooms: plans.flatMap((p) => p.rooms) });
assert.equal((ifcRooms.match(/IFCSPACE\(/g) || []).length, 4, 'an IfcSpace per room');
assert.equal(hall.building.rooms.length, 2, 'the hall\'s rooms');
assert.equal(buildingPlans(scene({ building: false })).floors.length, 0);

// Walls edited by hand (the floors found kept): without the wall at x = 8 the ground floor is one
// room; a wall drawn at x = 14 instead parts it again, with no door in it.
{
  const first = buildingPlans(points, {});
  const walls = first.floors.map((f) => f.segments.slice());
  const removed = [walls[0].filter(across), []];
  walls[0] = walls[0].filter((w) => !across(w));
  const without = buildingPlans(points, { found: first.found, walls, removed });
  assert.equal(without.floors[0].rooms.length, 1, `one room without the wall: ${areas(without.floors[0])}`);
  assert.ok(near(without.floors[0].rooms[0].area, 240, 0.04), `all of the floor: ${areas(without.floors[0])}`);
  assert.equal(without.floors[0].openings.filter((op) => op.kind === 'door').length, 0, 'its door gone with it');
  assert.deepEqual(areas(without.floors[1]), areas(plans[1]), 'the other storey as it was');
  walls[0].push({ x0: 14, y0: 0, x1: 14, y1: 12, z: 0, height: 2.8 });
  const drawn = buildingPlans(points, { found: first.found, walls, removed });
  assert.equal(drawn.floors[0].rooms.length, 2, `two rooms with a wall drawn: ${areas(drawn.floors[0])}`);
  assert.ok(near(drawn.floors[0].rooms[0].area, 168, 0.04) && near(drawn.floors[0].rooms[1].area, 72, 0.04), `168 and 72 m²: ${areas(drawn.floors[0])}`);
  assert.ok(drawn.floors[0].segments.some((w) => w.x0 === 14 && w.storey === 0 && w.z === drawn.floors[0].z), 'the drawn wall on the plan');
  // Rooms named by hand: a click's point in a room names it (the last name given holds; an empty
  // one gives back its number; one outside every room names none), in every file.
  const names = [[{ x: 17, y: 6, name: 'first' }, { x: 17, y: 6, name: ' 台所 & <1> ' }, { x: 5, y: 6, name: 'Hall' },
    { x: 5, y: 6, name: '' }, { x: 100, y: 100, name: 'nowhere' }], []];
  const named = buildingPlans(points, { found: first.found, walls, removed, names });
  const small = named.floors[0].rooms.find((r) => near(r.area, 72, 0.04)), large = named.floors[0].rooms.find((r) => near(r.area, 168, 0.04));
  assert.equal(small.name, '台所 & <1>', 'the room named');
  assert.equal(large.name, '1', 'its number back');
  assert.ok(named.floors[0].svg.includes('台所 &amp; &lt;1&gt;'), 'the name in the SVG, escaped');
  assert.ok(named.floors[0].dxf.includes('\\U+53F0\\U+6240 & <1> 72.0 m2'), 'the name in the DXF, as \\U+');
  assert.ok(roomsCsv([{ ...small, name: 'Hall, "east"' }]).includes(',"Hall, ""east""",'), 'a name with a comma quoted in the CSV');
  assert.ok(wallsIfc(named.floors[0].segments, { rooms: named.floors[0].rooms }).includes("'\\X2\\53F06240\\X0\\ & <1>'"), 'the name in the IFC, as \\X2\\');
  assert.deepEqual(areas(named.floors[0]), areas(drawn.floors[0]), 'the rooms as they were');
  // Doors and windows by hand: a window in the drawn wall (centred on the click, on its sill), taken
  // away and put in again further along; a door in the outer wall, which a window there replaces;
  // a click far from any wall puts none in.
  const openingEdits = [[{ op: 'window', x: 14.3, y: 6 }, { op: 'unopen', x: 14, y: 6.2 }, { op: 'window', x: 13.8, y: 3 },
    { op: 'door', x: 10, y: 0.2 }, { op: 'window', x: 10.2, y: 0 }, { op: 'door', x: 10, y: 0.1 }, { op: 'door', x: 7, y: 6 }], []];
  const opened = buildingPlans(points, { found: first.found, walls, removed, openingEdits });
  const close = (u, v) => Math.abs(u - v) <= 0.01;
  const hand = opened.floors[0].openings.filter((op) => op.hand);
  assert.equal(hand.length, 2, `two put in by hand: ${JSON.stringify(hand)}`);
  const win = hand.find((op) => op.kind === 'window'), door = hand.find((op) => op.kind === 'door');
  assert.ok(close(win.x0, 14) && close((win.y0 + win.y1) / 2, 3) && close(win.width, 1.2), `the window at y = 3: ${JSON.stringify(win)}`);
  assert.ok(close(win.bottom - opened.floors[0].z, 0.9) && close(win.height, 1.2), 'on its sill');
  assert.ok(close(door.y0, 0) && close((door.x0 + door.x1) / 2, 10) && close(door.bottom, opened.floors[0].z) && close(door.height, 2),
    `the door at x = 10, on the floor: ${JSON.stringify(door)}`);
  assert.equal(door.storey, 0);
  assert.equal(opened.floors[0].openings.length, drawn.floors[0].openings.length + 2, 'the others as they were');
  assert.ok(opened.floors[0].dxf.includes('\nDOORS\n') && /class="door"|<line/.test(opened.floors[0].svg), 'in the drawings');
  const voids = (f) => (wallsIfc(f.segments, { openings: f.openings }).match(/IFCOPENINGELEMENT/g) || []).length;
  assert.equal(voids(opened.floors[0]), voids(drawn.floors[0]) + 2, 'each an opening in its wall in the IFC');
}
// A thick wall found as its two faces (0.3 m apart), a doorway through both: one door. A gap
// smaller than 0.6 m either way with a sill is no window.
{
  const pts = [];
  for (const y of [0, 0.3]) for (let x = 0; x <= 8; x += 0.05) for (let h = 0; h <= 2.6; h += 0.05) {
    if (x > 3 && x < 4 && h < 2.1) continue;  // the doorway
    if (x > 6 && x < 6.5 && h > 1 && h < 1.5) continue;  // a 0.5 m hole
    pts.push(x, y, h);
  }
  const faces = [{ x0: 0, y0: 0, x1: 8, y1: 0 }, { x0: 0, y0: 0.3, x1: 8, y1: 0.3 }];
  const found = findOpenings(Float32Array.from(pts), faces, 0, 2.6, { reach: 0.1 });
  assert.equal(found.length, 1, `one opening in a thick wall: ${JSON.stringify(found)}`);
  assert.equal(found[0].kind, 'door');
  assert.ok(Math.abs((found[0].s0 + found[0].s1) / 2 - 3.5) < 0.15, 'the doorway');
}
console.log(`floors OK: floors at ${floors.map((f) => f.z.toFixed(2)).join(' and ')} m (${floors.map((f) => f.area.toFixed(0)).join(', ')} m²); ` +
  `storey plans of ${plans.map((p) => p.segments.length).join(' and ')} walls with their own inner walls; ` +
  `rooms of ${plans.map((p) => areas(p).map((a) => a.toFixed(1)).join(' + ')).join(' / ')} m²; ` +
  `a door ${door[0].width.toFixed(1)} x ${(door[0].top - door[0].bottom).toFixed(1)} m, a window ${win[0].width.toFixed(1)} x ${(win[0].top - win[0].bottom).toFixed(1)} m ` +
  `and one seen through its glass ${glazed.width.toFixed(1)} x ${(glazed.top - glazed.bottom).toFixed(1)} m; one storey gives none`);
