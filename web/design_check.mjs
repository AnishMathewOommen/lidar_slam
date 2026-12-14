// Checks reading a design's IFC (docs/demo/ifc_read.js) and measuring a map against it
// (docs/demo/design_diff.js) on made-up designs:
//   - STEP: strings with '' and \X2\ / \X4\ escapes, typed values, nested lists, comments;
//   - the walls this demo writes as IFC (wallsIfc) read back at their place and size, openings not
//     taken for elements;
//   - a hand-written file in millimetres: a mapped item (placed by its origin and target), a faceted
//     brep with a hole in a face, a triangulated face set, a wall cut by a half space and one cut only
//     within a bounded half space's bound;
//   - points on an L-shaped building's walls, one wall's 3 cm off and a cupboard's not part of the
//     design: the distances, the share within the tolerance, the off wall first in the list;
//   - the same points turned by 128° and moved: aligned back (to 0.2° and 2 cm), the same distances;
//   - the CSV (a name with a comma quoted) and the coloured PLY.
import assert from 'node:assert/strict';
import { decodeString, parseStep, readIfc, triangulate } from '../docs/demo/ifc_read.js';
import { compareDesign, designColor, designCsv, designPly, surfacePoints } from '../docs/demo/design_diff.js';
import { wallsIfc } from '../docs/demo/ifc.js';

const near = (a, b, tol) => Math.abs(a - b) <= tol;
const box = (t) => {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (let k = 0; k < t.length; k++) { lo[k % 3] = Math.min(lo[k % 3], t[k]); hi[k % 3] = Math.max(hi[k % 3], t[k]); }
  return { lo, hi };
};
const area = (t) => {
  let a = 0;
  for (let o = 0; o < t.length; o += 9) {
    const ux = t[o + 3] - t[o], uy = t[o + 4] - t[o + 1], uz = t[o + 5] - t[o + 2], vx = t[o + 6] - t[o], vy = t[o + 7] - t[o + 1], vz = t[o + 8] - t[o + 2];
    a += 0.5 * Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
  }
  return a;
};

// STEP.
assert.equal(decodeString("It's \\X2\\53F06240\\X0\\ \\X4\\0001F3E0\\X0\\ a\\\\b"), "It's 台所 🏠 a\\b");
{
  const e = parseStep("ISO-10303-21;\nDATA;\n#1= IFCWALL('g''1',$,'A',/* note */(1.5,-2.E-1,.T.),IFCLABEL('x'),(#2,#3),*);\n#2=IFCX(());\nENDSEC;");
  const w = e.get(1);
  assert.equal(w.type, 'IFCWALL');
  assert.equal(w.args[0], "g'1");
  assert.deepEqual(w.args[3], [1.5, -0.2, { enum: 'T' }]);
  assert.deepEqual(w.args[4], { type: 'IFCLABEL', args: ['x'] });
  assert.deepEqual(w.args[5], [{ ref: 2 }, { ref: 3 }]);
  assert.equal(w.args[6], null);
  assert.deepEqual(e.get(2).args, [[]]);
}
// A square with a square hole: 8 triangles covering 16 − 4 m².
{
  const tris = triangulate([[0, 0], [4, 0], [4, 4], [0, 4]], [[[1, 1], [1, 3], [3, 3], [3, 1]]]);
  const P = [[0, 0], [4, 0], [4, 4], [0, 4], [1, 1], [1, 3], [3, 3], [3, 1]];
  const a = tris.reduce((s, [i, j, k]) => s + Math.abs((P[j][0] - P[i][0]) * (P[k][1] - P[i][1]) - (P[j][1] - P[i][1]) * (P[k][0] - P[i][0])) / 2, 0);
  assert.ok(near(a, 12, 1e-9), `the hole left out: ${a}`);
}

// This demo's own IFC (walls with a door and a window), read back.
const L = [  // an L-shaped building's walls, 2.7 m high
  [0, 0, 12, 0], [12, 0, 12, 5], [12, 5, 6, 5], [6, 5, 6, 10], [6, 10, 0, 10], [0, 10, 0, 0], [6, 0, 6, 3],
].map(([x0, y0, x1, y1]) => ({ x0, y0, x1, y1, z: 0, height: 2.7 }));
const own = wallsIfc(L, { thickness: 0.2, openings: [
  { kind: 'door', x0: 2, y0: 0, x1: 2.9, y1: 0, bottom: 0, top: 2, width: 0.9, height: 2 },
  { kind: 'window', x0: 12, y0: 1, x1: 12, y1: 2.2, bottom: 0.9, top: 2.1, width: 1.2, height: 1.2 },
] });
const design = readIfc(own);
const walls = design.elements.filter((e) => e.type === 'IFCWALL');
assert.equal(walls.length, L.length, 'each wall read');
assert.ok(!design.elements.some((e) => e.type === 'IFCOPENINGELEMENT'), 'openings are not elements');
{
  const b = box(walls[0].triangles);
  assert.ok(near(b.lo[0], 0, 1e-6) && near(b.hi[0], 12, 1e-6) && near(b.lo[1], -0.1, 1e-6) && near(b.hi[1], 0.1, 1e-6) && near(b.hi[2], 2.7, 1e-6),
    `the first wall at its place: ${JSON.stringify(b)}`);
  // A closed box: 2 (12 x 0.2) + 2 (12 x 2.7) + 2 (0.2 x 2.7).
  assert.ok(near(area(walls[0].triangles), 2 * 2.4 + 2 * 32.4 + 2 * 0.54, 1e-6), `its surface: ${area(walls[0].triangles)}`);
  assert.equal(design.unit, 1);
}

// A hand-written file in millimetres.
{
  const text = `ISO-10303-21;
HEADER;FILE_SCHEMA(('IFC4'));ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCPROJECT('p',$,'t',$,$,$,$,$,#2);
#10=IFCCARTESIANPOINT((0.,0.,0.));
#11=IFCAXIS2PLACEMENT3D(#10,$,$);
#12=IFCLOCALPLACEMENT($,#11);
#20=IFCCARTESIANPOINT((10000.,0.,0.));
#21=IFCAXIS2PLACEMENT3D(#20,$,$);
#22=IFCLOCALPLACEMENT(#12,#21);
/* a 1 m cube as a triangulated face set, mapped by a target 2 m along y and turned 90 degrees */
#30=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(1000.,0.,0.),(1000.,1000.,0.),(0.,1000.,0.),(0.,0.,1000.),(1000.,0.,1000.),(1000.,1000.,1000.),(0.,1000.,1000.)));
#31=IFCTRIANGULATEDFACESET(#30,$,.T.,((1,3,2),(1,4,3),(5,6,7),(5,7,8),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,4,8),(3,8,7),(4,1,5),(4,5,8)),$);
#32=IFCSHAPEREPRESENTATION($,'Body','Tessellation',(#31));
#33=IFCREPRESENTATIONMAP(#11,#32);
#34=IFCCARTESIANPOINT((0.,2000.,0.));
#35=IFCDIRECTION((0.,1.,0.));
#36=IFCCARTESIANTRANSFORMATIONOPERATOR3D(#35,$,#34,$,$);
#37=IFCMAPPEDITEM(#33,#36);
#38=IFCSHAPEREPRESENTATION($,'Body','MappedRepresentation',(#37));
#39=IFCPRODUCTDEFINITIONSHAPE($,$,(#38));
#40=IFCFURNISHINGELEMENT('cube',$,'Cube \\X2\\7BB1\\X0\\',$,$,#22,#39,$);
/* a 2 m square plate with a 1 m square hole, as a faceted brep of one face */
#50=IFCCARTESIANPOINT((0.,0.,0.));#51=IFCCARTESIANPOINT((2000.,0.,0.));#52=IFCCARTESIANPOINT((2000.,2000.,0.));#53=IFCCARTESIANPOINT((0.,2000.,0.));
#54=IFCCARTESIANPOINT((500.,500.,0.));#55=IFCCARTESIANPOINT((500.,1500.,0.));#56=IFCCARTESIANPOINT((1500.,1500.,0.));#57=IFCCARTESIANPOINT((1500.,500.,0.));
#58=IFCPOLYLOOP((#50,#51,#52,#53));#59=IFCFACEOUTERBOUND(#58,.T.);
#60=IFCPOLYLOOP((#54,#55,#56,#57));#61=IFCFACEBOUND(#60,.T.);
#62=IFCFACE((#59,#61));#63=IFCCLOSEDSHELL((#62));#64=IFCFACETEDBREP(#63);
#65=IFCSHAPEREPRESENTATION($,'Body','Brep',(#64));#66=IFCPRODUCTDEFINITIONSHAPE($,$,(#65));
#67=IFCPLATE('plate',$,'Plate',$,$,#12,#66,$);
/* a wall 4 m long, 0.2 m thick, 3 m high, cut at 2.5 m by a half space whose normal points up */
#70=IFCCARTESIANPOINT((0.,-100.));#71=IFCCARTESIANPOINT((4000.,-100.));#72=IFCCARTESIANPOINT((4000.,100.));#73=IFCCARTESIANPOINT((0.,100.));
#74=IFCPOLYLINE((#70,#71,#72,#73,#70));#75=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#74);
#76=IFCDIRECTION((0.,0.,1.));#77=IFCEXTRUDEDAREASOLID(#75,#11,#76,3000.);
#78=IFCCARTESIANPOINT((0.,0.,2500.));#79=IFCAXIS2PLACEMENT3D(#78,$,$);#80=IFCPLANE(#79);
#81=IFCHALFSPACESOLID(#80,.F.);#82=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#77,#81);
#83=IFCSHAPEREPRESENTATION($,'Body','Clipping',(#82));#84=IFCPRODUCTDEFINITIONSHAPE($,$,(#83));
#85=IFCCARTESIANPOINT((0.,5000.,0.));#86=IFCAXIS2PLACEMENT3D(#85,$,$);#87=IFCLOCALPLACEMENT(#12,#86);
#88=IFCWALL('cut',$,'Cut',$,$,#87,#84,$,$);
/* the same wall cut at 2.5 m only over its first metre (a bounded half space) */
#90=IFCCARTESIANPOINT((-1000.,-1000.));#91=IFCCARTESIANPOINT((1000.,-1000.));#92=IFCCARTESIANPOINT((1000.,1000.));#93=IFCCARTESIANPOINT((-1000.,1000.));
#94=IFCPOLYLINE((#90,#91,#92,#93,#90));
#95=IFCPOLYGONALBOUNDEDHALFSPACE(#80,.F.,#11,#94);#96=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#77,#95);
#97=IFCSHAPEREPRESENTATION($,'Body','Clipping',(#96));#98=IFCPRODUCTDEFINITIONSHAPE($,$,(#97));
#99=IFCCARTESIANPOINT((0.,8000.,0.));#100=IFCAXIS2PLACEMENT3D(#99,$,$);#101=IFCLOCALPLACEMENT(#12,#100);
#102=IFCWALL('bounded',$,'Bounded',$,$,#101,#98,$,$);
/* an opening and a space are not elements */
#110=IFCOPENINGELEMENT('o',$,$,$,$,#12,#39,$,$);
#111=IFCSPACE('s',$,$,$,$,#12,#39,$,$,$,$);
ENDSEC;
END-ISO-10303-21;`;
  const r = readIfc(text);
  assert.equal(r.unit, 0.001);
  const by = Object.fromEntries(r.elements.map((e) => [e.guid, e]));
  assert.deepEqual(Object.keys(by).sort(), ['bounded', 'cube', 'cut', 'plate'], 'the elements, not the opening or the space');
  assert.equal(by.cube.name, 'Cube 箱');
  // The cube: turned 90° (x to y) about the target, at (10, 2): x from 9 to 10, y from 2 to 3.
  const c = box(by.cube.triangles);
  assert.ok(near(c.lo[0], 9, 1e-9) && near(c.hi[0], 10, 1e-9) && near(c.lo[1], 2, 1e-9) && near(c.hi[1], 3, 1e-9) && near(c.hi[2], 1, 1e-9), `the mapped cube: ${JSON.stringify(c)}`);
  assert.ok(near(area(by.cube.triangles), 6, 1e-9));
  assert.ok(near(area(by.plate.triangles), 3, 1e-9), `the plate's hole left out: ${area(by.plate.triangles)}`);
  const cut = box(by.cut.triangles);
  assert.ok(near(cut.hi[2], 2.5, 1e-9) && near(cut.lo[1], 4.9, 1e-9), `cut at 2.5 m: ${JSON.stringify(cut)}`);
  // Sides: 2 (4 x 2.5) + 2 (0.2 x 2.5); the bottom 4 x 0.2; no top (the cut is open).
  assert.ok(near(area(by.cut.triangles), 20 + 1 + 0.8, 1e-9), `the cut wall's surface: ${area(by.cut.triangles)}`);
  // Cut over x < 1 m only: up to 3 m beyond it.
  const bounded = box(by.bounded.triangles);
  assert.ok(near(bounded.hi[2], 3, 1e-9), 'the bounded cut leaves the rest whole');
  let highNearStart = 0;
  const bt = by.bounded.triangles;
  for (let k = 0; k < bt.length; k += 3) if (bt[k] < 0.9 && bt[k + 2] > 2.51) highNearStart++;
  assert.equal(highNearStart, 0, 'nothing above 2.5 m over the first metre');
}

// The map against the L-shaped design: points on its walls' faces (one wall 3 cm off), and a
// cupboard 1 m from every wall.
const pts = [];
let cupboard = 0;
{
  const sample = surfacePoints(walls, 0.08);
  for (let p = 0; p < sample.length; p += 3) {
    let [x, y, z] = [sample[p], sample[p + 1], sample[p + 2]];
    if (near(x, 12.1, 1e-6) && y > 0.2 && y < 4.8) x += 0.03;  // the outer face of the wall at x = 12, 3 cm out
    pts.push(x, y, z);
  }
  for (let i = 0; i <= 20; i++) for (let k = 0; k <= 30; k++) { pts.push(2.5 + 0.05 * i, 6, 0.05 * k); cupboard++; }
}
const map = Float32Array.from(pts);
const identity = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], t: [0, 0, 0] };
const same = compareDesign(map, walls, { transform: identity, tolerance: 0.02 });
{
  const s = same.summary;
  assert.equal(s.points - s.near, cupboard, `the cupboard not part of the design: ${s.points - s.near}`);
  assert.ok(s.median < 0.005, `most points on the design: ${s.median}`);
  const first = s.elements[0];
  assert.equal(first.index, 1, `the wall at x = 12 first: ${JSON.stringify(s.elements.slice(0, 2))}`);
  assert.ok(near(first.p90, 0.03, 0.002), `its points 3 cm off: ${first.p90}`);
  assert.ok(s.within / s.near > 0.85 && s.within / s.near < 0.99, `the off face outside 2 cm: ${s.within / s.near}`);
}
// Turned and moved: aligned back.
{
  const a = (128 * Math.PI) / 180, c = Math.cos(a), sn = Math.sin(a);
  const moved = new Float32Array(map.length);
  for (let p = 0; p < map.length; p += 3) {
    moved[p] = c * map[p] - sn * map[p + 1] + 31.5; moved[p + 1] = sn * map[p] + c * map[p + 1] - 7.25; moved[p + 2] = map[p + 2] + 1.3;
  }
  const r = compareDesign(moved, walls, { tolerance: 0.02 });
  assert.ok(r, 'aligned');
  const yaw = Math.atan2(r.T.R[3], r.T.R[0]);
  assert.ok(near(Math.abs(Math.atan2(Math.sin(yaw + a), Math.cos(yaw + a))), 0, 0.2 * Math.PI / 180), `turned back: ${(yaw * 180) / Math.PI}`);
  // Where (31.5, -7.25, 1.3) goes: the origin.
  const o = [r.T.R[0] * 31.5 + r.T.R[1] * -7.25 + r.T.R[2] * 1.3 + r.T.t[0], r.T.R[3] * 31.5 + r.T.R[4] * -7.25 + r.T.R[5] * 1.3 + r.T.t[1],
    r.T.R[6] * 31.5 + r.T.R[7] * -7.25 + r.T.R[8] * 1.3 + r.T.t[2]];
  assert.ok(Math.hypot(...o) < 0.02, `moved back: ${o}`);
  assert.equal(r.summary.elements[0].index, 1, 'the same wall first');
  assert.ok(near(r.summary.within / r.summary.near, same.summary.within / same.summary.near, 0.02), 'the same share within');
}
// Files.
{
  const s = { ...same.summary, elements: same.summary.elements.map((e, k) => (k ? e : { ...e, name: 'Wall, east' })) };
  const csv = designCsv(s, { title: 'test' });
  assert.ok(csv.startsWith('# test\n'));
  assert.ok(csv.includes('guid,type,name,storey,points,median_cm,p90_cm,within_tolerance_pct\n'));
  assert.ok(csv.includes(',IFCWALL,"Wall, east",'), 'a name with a comma quoted');
  const ply = designPly(map, same.distance, 0.02);
  const head = new TextDecoder().decode(ply.slice(0, 400));
  assert.ok(head.includes(`element vertex ${map.length / 3}\n`) && head.includes('property float distance\n'));
  assert.equal(ply.length, head.indexOf('end_header\n') + 11 + 19 * (map.length / 3));
  assert.deepEqual(designColor(0.01, 0.02), [0.13, 0.77, 0.37]);
  assert.deepEqual(designColor(NaN, 0.02), [0.42, 0.45, 0.5]);
}
console.log(`design OK: STEP read, this demo's IFC and a hand-written one in mm (mapped item, brep with a hole, face set, cuts) at their place and size; ` +
  `the L-shaped building's off wall first (3 cm), the cupboard left out, aligned back from 128°`);
