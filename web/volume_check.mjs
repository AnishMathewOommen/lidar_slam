// Checks the page's volume tool (docs/demo/volume.js) on a synthetic site: sloping ground with a
// cone-shaped pile (radius 5 m, 3 m high: 78.54 m³) and a cone-shaped pit (radius 3 m, 1 m deep:
// 9.42 m³). Inside a polygon drawn on the ground around each, the edge base finds the slope and
// the volume comes within 2 %; with a hole in the scan (a strip with no points) it holds; the
// lowest and given-height bases add the wedge of ground above them; the CSV and SVG carry the
// totals.
//
//   node web/volume_check.mjs
import { basePlane, insidePolygon, thicknessRange, measureVolume, polygonArea, surfaceGrid, volumeCsv, volumeSvg } from '../docs/demo/volume.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };
const near = (v, want, tol) => Math.abs(v - want) <= tol;

const ground = (x, y) => 0.1 * x + 0.05 * y;
const pile = (x, y) => Math.max(0, 3 * (1 - Math.hypot(x, y) / 5));
const pit = (x, y) => -Math.max(0, 1 - Math.hypot(x - 20, y) / 3);
const surface = (x, y) => ground(x, y) + pile(x, y) + pit(x, y);
const make = (skip = () => false) => {
  const pts = [];
  for (let x = -10; x <= 30; x += 0.1) for (let y = -10; y <= 10; y += 0.1) {
    if (!skip(x, y)) pts.push(x + 0.03 * Math.sin(7 * y), y + 0.03 * Math.cos(5 * x), surface(x, y));
  }
  return Float32Array.from(pts);
};
const cloud = make();
const count = cloud.length / 3;
const PILE = 78.54, PIT = Math.PI * 9 / 3;
const around = [[-7, -7], [7, -6.5], [7.5, 7], [-6.5, 7.2]];
const aroundPit = [[15.5, -4.5], [24.5, -4.5], [24.5, 4.5], [15.5, 4.5]];

check(insidePolygon(around, 0, 0) && !insidePolygon(around, 8, 0), 'inside the polygon');
check(near(polygonArea([[0, 0], [2, 0], [2, 3], [0, 3]]), 6, 1e-9), 'the polygon area');

const v = measureVolume(cloud, count, around);
check(near(v.base.b, 0.1, 0.005) && near(v.base.c, 0.05, 0.005) && near(v.base.a, 0, 0.02), `the edge base follows the slope (${v.base.a.toFixed(3)} + ${v.base.b.toFixed(4)} x + ${v.base.c.toFixed(4)} y)`);
check(near(v.fill, PILE, 0.02 * PILE), `the pile is ${PILE} m³ (${v.fill.toFixed(2)})`);
check(v.cut < 0.5, `nothing to cut around the pile (${v.cut.toFixed(2)} m³)`);
check(near(v.maxUp, 3, 0.15), `the pile is 3 m high, its sharp tip averaged over a square (${v.maxUp.toFixed(2)})`);
check(near(v.area, polygonArea(around), 0.02 * polygonArea(around)) && v.known === 1, `the area is the polygon's and all known (${v.area.toFixed(1)} m², ${(100 * v.known).toFixed(1)} %)`);

const p = measureVolume(cloud, count, aroundPit);
check(near(p.cut, PIT, 0.03 * PIT) && p.fill < 0.3, `the pit is ${PIT.toFixed(2)} m³ cut (${p.cut.toFixed(2)}, fill ${p.fill.toFixed(2)})`);
check(near(p.net, -p.cut + p.fill, 1e-6), 'net is fill minus cut');

// A strip without points across the pile (a scan shadow): filled from its sides.
const holed = make((x, y) => x > -1 && x < 0.5);
const h = measureVolume(holed, holed.length / 3, around);
check(h.known === 1 && near(h.fill, PILE, 0.03 * PILE), `a 1.5 m gap in the scan is filled (${h.fill.toFixed(2)} m³)`);

// A level base at the edge's lowest point: the sloping ground's wedge above it counts too.
const low = measureVolume(cloud, count, around, { base: 'lowest' });
check(low.base.b === 0 && low.fill > v.fill + 50, `the lowest base adds the slope above it (${low.fill.toFixed(1)} m³)`);
const given = measureVolume(cloud, count, around, { base: 'height', height: 10 });
check(given.fill === 0 && given.cut > 1500, `a base above everything is all cut (${given.cut.toFixed(0)} m³)`);

// Order independence and the grid itself.
const order = new Uint32Array(count).map((_, k) => k).sort((a, b) => ((a * 2654435761) >>> 0) - ((b * 2654435761) >>> 0));
const shuffled = new Float32Array(cloud.length);
order.forEach((k, n) => shuffled.set(cloud.subarray(3 * k, 3 * k + 3), 3 * n));
check(near(measureVolume(shuffled, count, around).fill, v.fill, 1e-3), 'the order of the points does not matter');
check(surfaceGrid(cloud, count, [[0, 0], [1, 1]]) === null && measureVolume(new Float32Array(0), 0, around) === null, 'no polygon or no points, no volume');
const g = surfaceGrid(cloud, count, around);
check(basePlane(g, 'height', 2).a === 2, 'a given height is the base');

const spike = v.thickness.slice();
for (let k = 0; k < 10; k++) spike[k * 101] = 25;
check(near(thicknessRange(spike), thicknessRange(v.thickness), 0.2) && thicknessRange(v.thickness) < 3, 'a few tall squares (a tree) leave the colour scale as it is');
// Georeferenced: the polygon and the grid in the moved frame, the same volume.
const placed = { yaw: 0.7, tx: 500, ty: -300 };
const pc = Math.cos(placed.yaw), ps = Math.sin(placed.yaw);
const movedPolygon = around.map(([x, y]) => [pc * x - ps * y + placed.tx, ps * x + pc * y + placed.ty]);
const m = measureVolume(cloud, count, movedPolygon, { placed });
check(near(m.fill, v.fill, 0.01 * v.fill) && near(m.area, v.area, 0.02 * v.area), `georeferenced, the same volume (${m.fill.toFixed(2)} m³)`);
check(m.grid.minX > 480 && m.grid.minY < -290, 'georeferenced, the grid is in the moved frame');
check(volumeCsv(m, movedPolygon, { frame: 'saved (georeferenced)' }).includes('frame,saved (georeferenced),'), 'the CSV names its frame');
// The files.
const csv = volumeCsv(v, around, { title: 'pile' }).split('\n');
check(csv[0] === 'item,value,unit' && csv.some((l) => l.startsWith('fill (above the base),78.') || l.startsWith('fill (above the base),77.') || l.startsWith('fill (above the base),79.')), 'the CSV has the fill');
check(csv.filter((l) => l.startsWith('polygon ')).length === 2 * around.length, 'the CSV has the polygon');
const svg = volumeSvg(v, around, { title: 'pile' });
check(svg.startsWith('<svg') && svg.includes('<polygon') && /fill 7\d\.\d+ m³/.test(svg) && svg.includes('0 (base)'), 'the SVG has the squares, the polygon, the totals and the legend');

if (failures.length) {
  console.error(`volume_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`volume_check: ok (pile ${v.fill.toFixed(2)} of ${PILE} m³, pit ${p.cut.toFixed(2)} of ${PIT.toFixed(2)} m³, with a gap ${h.fill.toFixed(2)} m³)`);
