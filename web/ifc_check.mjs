// Checks the page's IFC export (docs/demo/ifc.js): the wall plan of a synthetic room (four walls,
// one standing on a 0.5 m step, one 3 m high) as IFC4. The file is ISO-10303-21 with every
// reference defined, one IfcWall per wall in the storey, reals written as reals, ids that are
// 22-character IFC GUIDs, unique and the same for the same plan; each wall is placed at its foot,
// along its line, extruded its height; a GNSS origin lands on the site; a room is an IfcSpace. (The file was also checked
// with IfcOpenShell 0.9: no schema or rule issues, and its geometry matches.)
//
//   node web/ifc_check.mjs
import { compoundAngle, ifcGuid, stepReal, wallsIfc } from '../docs/demo/ifc.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

const segments = [
  { x0: 0, y0: 0, x1: 20, y1: 0, z: 0, height: 6 }, { x0: 20, y0: 0, x1: 20, y1: 12, z: 0, height: 6 },
  { x0: 20, y0: 12, x1: 0, y1: 12, z: 0.5, height: 5.5 }, { x0: 0, y0: 12, x1: 0, y1: 0, z: 0, height: 3 },
];
const origin = { latitude: 35.681236, longitude: 139.767125, altitude: 40 };
const ifc = wallsIfc(segments, { origin, timestamp: '2026-12-12T00:00:00' });

check(ifc.startsWith('ISO-10303-21;\nHEADER;') && ifc.trimEnd().endsWith('END-ISO-10303-21;') && ifc.includes("FILE_SCHEMA(('IFC4'));"), 'an IFC4 STEP file');
const entities = new Map();
for (const line of ifc.split('\n')) {
  const m = /^#(\d+)=([A-Z0-9]+)\((.*)\);$/.exec(line);
  if (m) entities.set(Number(m[1]), { type: m[2], args: m[3] });
}
const refs = [...ifc.matchAll(/#(\d+)/g)].map((m) => Number(m[1]));
check(refs.every((r) => entities.has(r)), 'every reference is defined');
const ofType = (type) => [...entities.values()].filter((e) => e.type === type);
check(ofType('IFCWALL').length === 4, `one IfcWall per wall (${ofType('IFCWALL').length})`);
for (const type of ['IFCPROJECT', 'IFCSITE', 'IFCBUILDING', 'IFCBUILDINGSTOREY', 'IFCUNITASSIGNMENT']) check(ofType(type).length === 1, `one ${type}`);
check(ofType('IFCRELAGGREGATES').length === 3, 'project, site, building and storey nested');
const contained = ofType('IFCRELCONTAINEDINSPATIALSTRUCTURE');
check(contained.length === 1 && (contained[0].args.match(/#\d+/g) || []).length === 5, 'the walls are in the storey');

// Reals: no bare integers among the coordinates.
check(ofType('IFCCARTESIANPOINT').every((e) => /^\(-?\d+\.\d*(,-?\d+\.\d*)+\)$/.test(e.args)), 'coordinates are written as reals');
check(stepReal(3) === '3.' && stepReal(-0.00001) === '0.' && stepReal(1.23456) === '1.2346' && stepReal(1e-9) === '0.', 'STEP reals');

// Ids.
const guids = [...ifc.matchAll(/\('([0-9A-Za-z_$]{22})'/g)].map((m) => m[1]);
check(guids.length === 4 + 4 + 3 + 1 && new Set(guids).size === guids.length, `unique ids (${guids.length})`);
check(guids.every((g) => /^[0-3][0-9A-Za-z_$]{21}$/.test(g)), 'ids are IFC GUIDs (22 characters, 128 bits)');
check(wallsIfc(segments, { origin, timestamp: '2026-12-12T00:00:00' }) === ifc, 'the same plan gives the same file');
check(ifcGuid('a') !== ifcGuid('b') && ifcGuid('a') === ifcGuid('a'), 'ids follow their content');

// The walls: placed at their foot along their line, the profile their length by the thickness,
// extruded their height (at least 0.5 m).
const wall3 = ofType('IFCWALL')[2].args;
check(/'Wall 3'/.test(wall3) && /20\. m long, 5\.5 m high/.test(wall3), 'the third wall is named with its size');
const profiles = ofType('IFCRECTANGLEPROFILEDEF').map((e) => e.args.split(',').slice(-2).map(Number));
check(JSON.stringify(profiles) === JSON.stringify([[20, 0.2], [12, 0.2], [20, 0.2], [12, 0.2]]), 'profiles are length x 0.2 m');
const heights = ofType('IFCEXTRUDEDAREASOLID').map((e) => Number(e.args.split(',').pop()));
check(JSON.stringify(heights) === JSON.stringify([6, 6, 5.5, 3]), 'extruded their heights');
check(ifc.includes('IFCCARTESIANPOINT((20.,12.,0.5))') && ifc.includes('IFCDIRECTION((-1.,0.,0.))'), 'the third wall stands at its foot, along its line');
const low = /IFCEXTRUDEDAREASOLID\(.*,([\d.]+)\);/.exec(wallsIfc([{ x0: 0, y0: 0, x1: 1, y1: 0, z: 0, height: 0 }]));
check(low && Number(low[1]) === 0.5, 'a wall without a height is 0.5 m high');
check(!wallsIfc([{ x0: 1, y0: 1, x1: 1, y1: 1, z: 0, height: 3 }]).includes('IFCWALL('), 'a wall of no length is left out');
check(wallsIfc(segments, { thickness: 0.35 }).includes(',20.,0.35)'), 'the thickness is the one given');

// The site: the GNSS origin.
const site = ofType('IFCSITE')[0].args;
check(site.includes('(35,40,52,449600)') && site.includes('(139,46,1,650000)') && site.includes(',40.,'), 'the site carries the origin');
check(JSON.stringify(compoundAngle(-33.5)) === JSON.stringify([-33, -30, 0, 0]), 'a southern latitude keeps its sign');
check(wallsIfc(segments).includes("IFCSITE(") && /IFCSITE\([^;]*\.ELEMENT\.,\$,\$,\$/.test(wallsIfc(segments)), 'without an origin the site has none');

// Rooms: an IfcSpace each, in the storey, its outline extruded to the ceiling, with its area.
const room = { name: '1', area: 239.04, outline: [[0.1, 0.1], [19.9, 0.1], [19.9, 11.9], [0.1, 11.9]], z: 0, height: 2.7, storey: 0 };
const withRoom = wallsIfc(segments, { rooms: [room] });
check((withRoom.match(/IFCSPACE\(/g) || []).length === 1 && /IFCSPACE\('[^']{22}',\$,'1','239\.04 m2 \(measured\)'/.test(withRoom), 'a room is an IfcSpace, named with its area');
check(/IFCPOLYLINE\(\((#\d+),#\d+,#\d+,#\d+,\1\)\)/.test(withRoom) && withRoom.includes('IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,'), 'its outline is a closed profile');
check(/IFCEXTRUDEDAREASOLID\(#\d+,#\d+,#\d+,2\.7\)/.test(withRoom), 'extruded to its ceiling');
check(withRoom.includes("IFCQUANTITYAREA('NetFloorArea',$,$,239.04,$)") && withRoom.includes("'Qto_SpaceBaseQuantities'"), 'with its net floor area');
check((withRoom.match(/IFCRELAGGREGATES\(/g) || []).length === 4, 'aggregated in the storey');
const roomRefs = [...withRoom.matchAll(/#(\d+)/g)].map((m) => Number(m[1]));
const roomIds = new Set([...withRoom.matchAll(/^#(\d+)=/gm)].map((m) => Number(m[1])));
check(roomRefs.every((r) => roomIds.has(r)), 'every reference of the rooms is defined');

if (failures.length) {
  console.error(`ifc_check: ${failures.length} failure(s)`);
  for (const f of failures) console.error(`  - ${f}`);
  process.exit(1);
}
console.log(`ifc_check: ok (${ofType('IFCWALL').length} walls, ${entities.size} entities)`);
