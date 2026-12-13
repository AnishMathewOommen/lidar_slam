// The wall plan as an IFC4 model (Scan to BIM): a project in metres with a site, a building and
// one storey holding an IfcWall per wall of the plan (site_plan.js segments; and an IfcSpace per
// room, when given), each a rectangle of the wall's length and `thickness` (a scan sees a wall's faces, not its core: 0.2 m by default)
// along its line, extruded up its measured height from the ground at its foot, with its axis
// line. Coordinates are those of the segments (the saved frame); with a GNSS origin the site
// carries its latitude, longitude and height. Global ids come from the content, so the same plan
// gives the same file. Pure JavaScript: web/ifc_check.mjs runs it in Node.

const IFC_GUID_CHARS = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$';

// A 22-character IFC global id (128 bits, base 64) from a string, by hashing it.
export function ifcGuid(text) {
  let h1 = 0x811c9dc5, h2 = 0x01000193, h3 = 0x9e3779b9, h4 = 0x85ebca6b;
  for (let k = 0; k < text.length; k++) {
    const c = text.charCodeAt(k);
    h1 = Math.imul(h1 ^ c, 0x01000193);
    h2 = Math.imul(h2 ^ c, 0x5bd1e995) ^ (h2 >>> 15);
    h3 = Math.imul(h3 + c, 0xcc9e2d51) ^ (h3 >>> 13);
    h4 = Math.imul(h4 ^ (c + k), 0x1b873593) ^ (h4 >>> 16);
  }
  let n = 0n;
  for (const h of [h1, h2, h3, h4]) n = (n << 32n) | BigInt(h >>> 0);
  let out = '';
  for (let i = 21; i >= 0; i--) out += IFC_GUID_CHARS[Number((n >> BigInt(6 * i)) & 63n)];
  return out;
}

// A STEP real: always with a decimal point ('3.', '-0.25'), to 0.1 mm.
export function stepReal(v, digits = 4) {
  let s = (Math.round(v * 10 ** digits) / 10 ** digits).toString();
  if (s === '-0') s = '0';
  if (/e/i.test(s)) s = Number(s).toFixed(digits);
  return s.includes('.') ? s : `${s}.`;
}
const stepString = (s) => `'${String(s).replace(/'/g, "''").replace(/[^\x20-\x7e]/g, '?')}'`;

// An angle in degrees as IfcCompoundPlaneAngleMeasure: (degrees, minutes, seconds, millionths),
// all of the angle's sign.
export function compoundAngle(deg) {
  const sign = deg < 0 ? -1 : 1;
  let micro = Math.round(Math.abs(deg) * 3600 * 1e6);
  const d = Math.floor(micro / 3600e6); micro -= d * 3600e6;
  const m = Math.floor(micro / 60e6); micro -= m * 60e6;
  const s = Math.floor(micro / 1e6); micro -= s * 1e6;
  return [d, m, s, micro].map((v) => sign * v);
}

// The IFC file (text) of the walls: segments [{x0, y0, x1, y1, z, height, storey}]. storeys: the
// floor heights of a building of several storeys (a segment's `storey` indexes them); none, one.
// rooms: [{name, area, outline: [[x, y], ...], z, height, storey}] as IfcSpace solids (their outline
// from the floor up to the ceiling) with their net floor area.
export function wallsIfc(segments, { thickness = 0.2, name = 'lidarslam scan', origin = null, timestamp = '1970-01-01T00:00:00', minHeight = 0.5, storeys = null, rooms = null } = {}) {
  const lines = [];
  let id = 0;
  const add = (entity) => { lines.push(`#${++id}=${entity};`); return `#${id}`; };
  const point3 = (x, y, z) => add(`IFCCARTESIANPOINT((${stepReal(x)},${stepReal(y)},${stepReal(z)}))`);
  const point2 = (x, y) => add(`IFCCARTESIANPOINT((${stepReal(x)},${stepReal(y)}))`);
  const seed = segments.map((s) => [s.x0, s.y0, s.x1, s.y1, s.z, s.height].map((v) => stepReal(v || 0, 3)).join(',')).join(';') + `|${thickness}|${name}`;
  const guid = (what) => stepString(ifcGuid(`${what}|${seed}`));

  const units = [
    add('IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)'), add('IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.)'),
    add('IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.)'), add('IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)'),
  ];
  const unitAssignment = add(`IFCUNITASSIGNMENT((${units.join(',')}))`);
  const origin3 = point3(0, 0, 0), up = add('IFCDIRECTION((0.,0.,1.))'), east = add('IFCDIRECTION((1.,0.,0.))');
  const world = add(`IFCAXIS2PLACEMENT3D(${origin3},${up},${east})`);
  const north = add('IFCDIRECTION((0.,1.))');
  const context = add(`IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,${world},${north})`);
  const body = add(`IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,${context},$,.MODEL_VIEW.,$)`);
  const axis = add(`IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Axis','Model',*,*,*,*,${context},$,.GRAPH_VIEW.,$)`);
  const project = add(`IFCPROJECT(${guid('project')},$,${stepString(name)},${stepString('Walls measured from a LiDAR SLAM map')},$,$,$,(${context}),${unitAssignment})`);

  const sitePlacement = add(`IFCLOCALPLACEMENT($,${world})`);
  const lat = origin && Number.isFinite(origin.latitude) ? `(${compoundAngle(origin.latitude).join(',')})` : '$';
  const lon = origin && Number.isFinite(origin.longitude) ? `(${compoundAngle(origin.longitude).join(',')})` : '$';
  const elevation = origin && Number.isFinite(origin.altitude) ? stepReal(origin.altitude) : '$';
  const site = add(`IFCSITE(${guid('site')},$,'Site',$,$,${sitePlacement},$,$,.ELEMENT.,${lat},${lon},${elevation},$,$)`);
  const buildingPlacement = add(`IFCLOCALPLACEMENT(${sitePlacement},${world})`);
  const building = add(`IFCBUILDING(${guid('building')},$,'Building',$,$,${buildingPlacement},$,$,.ELEMENT.,$,$,$)`);
  // The storeys share the building's frame (the walls keep their heights); each says its floor's.
  const storeyPlacement = add(`IFCLOCALPLACEMENT(${buildingPlacement},${world})`);
  const levels = storeys && storeys.length > 1 ? storeys : [0];
  const storeyIds = levels.map((z, k) => add(`IFCBUILDINGSTOREY(${guid(k ? `storey ${k}` : 'storey')},$,${
    stepString(levels.length > 1 ? `Storey ${k + 1}` : 'Ground floor')},$,$,${storeyPlacement},$,$,.ELEMENT.,${stepReal(z)})`));
  add(`IFCRELAGGREGATES(${guid('project-site')},$,$,$,${project},(${site}))`);
  add(`IFCRELAGGREGATES(${guid('site-building')},$,$,$,${site},(${building}))`);
  add(`IFCRELAGGREGATES(${guid('building-storey')},$,$,$,${building},(${storeyIds.join(',')}))`);

  const walls = levels.map(() => []);
  segments.forEach((s, k) => {
    const length = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    const height = Math.max(minHeight, s.height || 0);
    if (!(length > 1e-3)) return;
    // The wall's own frame: at its foot's start, x along it, z up.
    const along = add(`IFCDIRECTION((${stepReal((s.x1 - s.x0) / length, 6)},${stepReal((s.y1 - s.y0) / length, 6)},0.))`);
    const place = add(`IFCAXIS2PLACEMENT3D(${point3(s.x0, s.y0, s.z || 0)},${up},${along})`);
    const placement = add(`IFCLOCALPLACEMENT(${storeyPlacement},${place})`);
    const centre = add(`IFCAXIS2PLACEMENT2D(${point2(length / 2, 0)},$)`);
    const profile = add(`IFCRECTANGLEPROFILEDEF(.AREA.,$,${centre},${stepReal(length)},${stepReal(thickness)})`);
    const solid = add(`IFCEXTRUDEDAREASOLID(${profile},${world},${up},${stepReal(height)})`);
    const line = add(`IFCPOLYLINE((${point2(0, 0)},${point2(length, 0)}))`);
    const axisShape = add(`IFCSHAPEREPRESENTATION(${axis},'Axis','Curve2D',(${line}))`);
    const bodyShape = add(`IFCSHAPEREPRESENTATION(${body},'Body','SweptSolid',(${solid}))`);
    const shape = add(`IFCPRODUCTDEFINITIONSHAPE($,$,(${axisShape},${bodyShape}))`);
    const at = levels.length > 1 ? Math.min(levels.length - 1, Math.max(0, s.storey | 0)) : 0;
    walls[at].push(add(`IFCWALL(${guid(`wall ${k}`)},$,${stepString(`Wall ${k + 1}`)},${stepString(`${stepReal(length, 2)} m long, ${stepReal(height, 2)} m high (measured)`)},$,${placement},${shape},$,.STANDARD.)`));
  });
  const spaces = levels.map(() => []);
  (rooms || []).forEach((r, k) => {
    if (!r.outline || r.outline.length < 3) return;
    const z = r.z || 0, height = Math.max(minHeight, r.height || 2.5);
    const placement = add(`IFCLOCALPLACEMENT(${storeyPlacement},${add(`IFCAXIS2PLACEMENT3D(${point3(0, 0, z)},${up},${east})`)})`);
    const ring = r.outline.map(([x, y]) => point2(x, y));
    const profile = add(`IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,${add(`IFCPOLYLINE((${[...ring, ring[0]].join(',')}))`)})`);
    const solid = add(`IFCEXTRUDEDAREASOLID(${profile},${world},${up},${stepReal(height)})`);
    const shape = add(`IFCPRODUCTDEFINITIONSHAPE($,$,(${add(`IFCSHAPEREPRESENTATION(${body},'Body','SweptSolid',(${solid}))`)}))`);
    const at = levels.length > 1 ? Math.min(levels.length - 1, Math.max(0, r.storey | 0)) : 0;
    const what = `space ${k}|${stepReal(r.area, 2)}|${stepReal(z, 3)}`;
    const space = add(`IFCSPACE(${guid(what)},$,${stepString(r.name)},${stepString(`${stepReal(r.area, 2)} m2 (measured)`)},$,${placement},${shape},$,.ELEMENT.,.INTERNAL.,$)`);
    const area = add(`IFCQUANTITYAREA('NetFloorArea',$,$,${stepReal(r.area, 2)},$)`);
    const quantities = add(`IFCELEMENTQUANTITY(${guid(`${what} quantities`)},$,'Qto_SpaceBaseQuantities',$,$,(${area}))`);
    add(`IFCRELDEFINESBYPROPERTIES(${guid(`${what} area`)},$,$,$,(${space}),${quantities})`);
    spaces[at].push(space);
  });
  spaces.forEach((ids, k) => {
    if (ids.length) add(`IFCRELAGGREGATES(${guid(k ? `storey-spaces ${k}` : 'storey-spaces')},$,$,$,${storeyIds[k]},(${ids.join(',')}))`);
  });
  walls.forEach((ids, k) => {
    if (ids.length) add(`IFCRELCONTAINEDINSPATIALSTRUCTURE(${guid(k ? `storey-walls ${k}` : 'storey-walls')},$,$,$,(${ids.join(',')}),${storeyIds[k]})`);
  });

  return ['ISO-10303-21;', 'HEADER;', "FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');",
    `FILE_NAME('lidarslam_walls.ifc',${stepString(timestamp)},(''),(''),'lidarslam','lidarslam browser demo','');`,
    "FILE_SCHEMA(('IFC4'));", 'ENDSEC;', 'DATA;', ...lines, 'ENDSEC;', 'END-ISO-10303-21;', ''].join('\n');
}
