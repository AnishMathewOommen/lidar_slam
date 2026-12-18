// A design's IFC (STEP, IFC2X3 or IFC4) read for its geometry: each building element's body as
// triangles in metres, in the file's world frame (its placements followed down from the site).
//
// What is read: extruded profiles (rectangles, circles, polylines and composite curves of line
// segments, with voids), faceted breps (faces with holes),
// triangulated and polygonal face sets, face-based surface models, mapped items, and booleans: a
// difference with a half space cuts the first operand by its plane (a bounded one only within its
// bound); any other boolean is drawn as its first operand. Openings, spaces, the site, the building and
// its storeys are not elements; anything else with a body is. Geometry this does not read is counted
// in `skipped` by type. Pure JavaScript: web/design_check.mjs runs it in Node.
//
// BSD-2-Clause, part of the lidarslam browser demo.

// ---------------------------------------------------------------------------------- STEP ---
// The DATA section's entities: Map id -> {type, args}. An argument is a number, a string, a
// reference ({ref: id}), an enumeration ({enum: 'X'}), null ($ or *), a list, or a typed value
// ({type, args}).
export function parseStep(text) {
  const entities = new Map();
  const start = text.indexOf('DATA;');
  const body = start >= 0 ? text.slice(start + 5) : text;
  const re = /#(\d+)\s*=\s*([A-Za-z0-9_]+)\s*\(/g;
  let m;
  while ((m = re.exec(body))) {
    const id = Number(m[1]);
    const at = { i: re.lastIndex };
    try {
      const args = readList(body, at);
      entities.set(id, { type: m[2].toUpperCase(), args });
    } catch (e) {
      // A record this cannot read is left out.
    }
    re.lastIndex = at.i;
  }
  return entities;
}
// A list's items from at.i (just past its '(') to its ')'.
function readList(s, at) {
  const out = [];
  for (;;) {
    skipSpace(s, at);
    const c = s[at.i];
    if (c === ')') { at.i++; return out; }
    if (c === ',') { at.i++; continue; }
    if (c === undefined) throw new Error('unterminated');
    out.push(readValue(s, at));
  }
}
function skipSpace(s, at) {
  for (;;) {
    while (at.i < s.length && /\s/.test(s[at.i])) at.i++;
    if (s[at.i] === '/' && s[at.i + 1] === '*') {
      const end = s.indexOf('*/', at.i + 2);
      at.i = end < 0 ? s.length : end + 2;
    } else return;
  }
}
function readValue(s, at) {
  const c = s[at.i];
  if (c === '(') { at.i++; return readList(s, at); }
  if (c === '#') {
    const m = /^#(\d+)/.exec(s.slice(at.i, at.i + 24));
    at.i += m[0].length;
    return { ref: Number(m[1]) };
  }
  if (c === "'") {
    let j = at.i + 1, raw = '';
    for (;;) {
      const q = s.indexOf("'", j);
      if (q < 0) throw new Error('unterminated string');
      raw += s.slice(j, q);
      if (s[q + 1] === "'") { raw += "'"; j = q + 2; } else { at.i = q + 1; break; }
    }
    return decodeString(raw);
  }
  if (c === '.') {
    const end = s.indexOf('.', at.i + 1);
    const v = s.slice(at.i + 1, end);
    at.i = end + 1;
    return { enum: v.toUpperCase() };
  }
  if (c === '$' || c === '*') { at.i++; return null; }
  if (c === '"') {  // binary
    const end = s.indexOf('"', at.i + 1);
    at.i = end + 1;
    return null;
  }
  const word = /^[A-Za-z_][A-Za-z0-9_]*/.exec(s.slice(at.i, at.i + 64));
  if (word) {
    at.i += word[0].length;
    skipSpace(s, at);
    if (s[at.i] === '(') { at.i++; return { type: word[0].toUpperCase(), args: readList(s, at) }; }
    return { enum: word[0].toUpperCase() };
  }
  const num = /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?/.exec(s.slice(at.i, at.i + 64));
  if (!num) throw new Error(`unexpected ${c}`);
  at.i += num[0].length;
  return Number(num[0]);
}
// ISO 10303-21 escapes: \X2\hhhh..\X0\, \X4\hhhhhhhh..\X0\, \X\hh, \S\c, \\ (and '' already).
export function decodeString(raw) {
  return raw
    .replace(/\\X2\\([0-9A-Fa-f]*)\\X0\\/g, (_, h) => String.fromCharCode(...(h.match(/.{4}/g) || []).map((u) => parseInt(u, 16))))
    .replace(/\\X4\\([0-9A-Fa-f]*)\\X0\\/g, (_, h) => String.fromCodePoint(...(h.match(/.{8}/g) || []).map((u) => parseInt(u, 16))))
    .replace(/\\X\\([0-9A-Fa-f]{2})/g, (_, h) => String.fromCharCode(parseInt(h, 16)))
    .replace(/\\S\\(.)/g, (_, c) => String.fromCharCode(c.charCodeAt(0) + 128))
    .replace(/\\\\/g, '\\');
}

// ------------------------------------------------------------------------------- matrices ---
// 4 x 4, column-major as three.js keeps them: m[col * 4 + row].
const IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
function multiply(a, b) {
  const out = new Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
  }
  return out;
}
const transformPoint = (m, [x, y, z]) => [m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]];
const norm = (v) => { const l = Math.hypot(...v) || 1; return v.map((c) => c / l); };
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
function frame(origin, z, x) {
  const Z = norm(z);
  let X = x.map((c, k) => c - dot(x, Z) * Z[k]);
  if (Math.hypot(...X) < 1e-9) X = Math.abs(Z[0]) < 0.9 ? cross([0, 1, 0], Z) : cross(Z, [0, 0, 1]);
  X = norm(X);
  const Y = cross(Z, X);
  return [...X, 0, ...Y, 0, ...Z, 0, ...origin, 1];
}

// ------------------------------------------------------------------------------- polygons ---
// Ear clipping of a simple polygon ([[x, y], ...], either winding) with holes (each a polygon inside
// it, joined to it by a cut): triangles as index triples into [...outer, ...holes[0], ...].
export function triangulate(outer, holes = []) {
  if (outer.length < 3) return [];
  const P = [...outer, ...holes.flat()];
  const signed = (ring) => { let a = 0; for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) a += P[ring[j]][0] * P[ring[i]][1] - P[ring[i]][0] * P[ring[j]][1]; return a; };
  let seq = [...outer.keys()];
  if (signed(seq) < 0) seq.reverse();
  // Holes clockwise, the one reaching farthest right first, each joined at its rightmost corner to
  // the nearest corner of the polygon so far that it sees.
  let start = outer.length;
  const rings = holes.map((h) => { const r = h.map((_, k) => start + k); start += h.length; return r; }).filter((r) => r.length >= 3);
  for (const r of rings) if (signed(r) > 0) r.reverse();
  rings.sort((r1, r2) => Math.max(...r2.map((i) => P[i][0])) - Math.max(...r1.map((i) => P[i][0])));
  const crosses = (a, b, c, d) => {
    const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
  };
  rings.forEach((ring, h) => {
    let mk = 0;
    for (let k = 1; k < ring.length; k++) if (P[ring[k]][0] > P[ring[mk]][0]) mk = k;
    const m = P[ring[mk]];
    const order = [...seq.keys()].sort((u, v) => Math.hypot(P[seq[u]][0] - m[0], P[seq[u]][1] - m[1]) - Math.hypot(P[seq[v]][0] - m[0], P[seq[v]][1] - m[1]));
    const edges = [seq, ...rings.slice(h)];
    let at = order[0];
    for (const u of order) {
      const v = P[seq[u]];
      const blocked = edges.some((r) => r.some((i, k) => {
        const j = r[(k + 1) % r.length];
        return crosses(m, v, P[i], P[j]);
      }));
      if (!blocked) { at = u; break; }
    }
    const loop = [...ring.slice(mk), ...ring.slice(0, mk), ring[mk]];
    seq = [...seq.slice(0, at + 1), ...loop, seq[at], ...seq.slice(at + 1)];
  });
  const out = [];
  const crossZ = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  const same = (p, q) => p[0] === q[0] && p[1] === q[1];
  const inside = (p, a, b, c) => !same(p, a) && !same(p, b) && !same(p, c) && crossZ(a, b, p) >= 0 && crossZ(b, c, p) >= 0 && crossZ(c, a, p) >= 0;
  let guard = 0;
  const n = seq.length;
  while (seq.length > 3 && guard++ < 10 * n) {
    let clipped = false;
    for (let k = 0; k < seq.length; k++) {
      const i0 = seq[(k + seq.length - 1) % seq.length], i1 = seq[k], i2 = seq[(k + 1) % seq.length];
      const a = P[i0], b = P[i1], c = P[i2];
      if (crossZ(a, b, c) <= 1e-12) continue;
      let ear = true;
      for (const j of seq) {
        if (j === i0 || j === i1 || j === i2) continue;
        if (inside(P[j], a, b, c)) { ear = false; break; }
      }
      if (!ear) continue;
      out.push([i0, i1, i2]);
      seq.splice(k, 1);
      clipped = true;
      break;
    }
    if (!clipped) break;  // not simple: what is left as a fan
  }
  for (let k = 1; k + 1 < seq.length; k++) out.push([seq[0], seq[k], seq[k + 1]]);
  return out;
}
// A 3-D polygon's triangles (in its own plane), with holes: index triples into [...points, ...holes].
function triangulate3(points, holes = []) {
  if (points.length < 3) return [];
  // Newell's normal.
  const nrm = [0, 0, 0];
  for (let i = 0; i < points.length; i++) {
    const a = points[i], b = points[(i + 1) % points.length];
    nrm[0] += (a[1] - b[1]) * (a[2] + b[2]); nrm[1] += (a[2] - b[2]) * (a[0] + b[0]); nrm[2] += (a[0] - b[0]) * (a[1] + b[1]);
  }
  const ax = Math.abs(nrm[0]), ay = Math.abs(nrm[1]), az = Math.abs(nrm[2]);
  const drop = az >= ax && az >= ay ? 2 : ay >= ax ? 1 : 0;
  const flat = (p) => (drop === 2 ? [p[0], p[1]] : drop === 1 ? [p[2], p[0]] : [p[1], p[2]]);
  return triangulate(points.map(flat), holes.map((h) => h.map(flat)));
}

// Triangles (flat xyz) cut by a plane (through o, normal n): the parts on the side `keep` (1: the
// normal's, -1: the other) pushed to `out`.
function clipTriangles(tris, o, n, keep, out) {
  const side = (x, y, z) => keep * ((x - o[0]) * n[0] + (y - o[1]) * n[1] + (z - o[2]) * n[2]);
  for (let t = 0; t + 8 < tris.length; t += 9) {
    const poly = [];
    for (let v = 0; v < 3; v++) {
      const a = [tris[t + 3 * v], tris[t + 3 * v + 1], tris[t + 3 * v + 2]];
      const bi = t + 3 * ((v + 1) % 3), b = [tris[bi], tris[bi + 1], tris[bi + 2]];
      const da = side(...a), db = side(...b);
      if (da >= 0) poly.push(a);
      if ((da >= 0) !== (db >= 0)) {
        const u = da / (da - db);
        poly.push([a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])]);
      }
    }
    for (let k = 1; k + 1 < poly.length; k++) out.push(...poly[0], ...poly[k], ...poly[k + 1]);
  }
}

// ---------------------------------------------------------------------------------- read ---
export const NOT_ELEMENTS = new Set(['IFCOPENINGELEMENT', 'IFCSPACE', 'IFCSITE', 'IFCBUILDING', 'IFCBUILDINGSTOREY', 'IFCPROJECT',
  'IFCANNOTATION', 'IFCGRID', 'IFCVIRTUALELEMENT', 'IFCOPENINGSTANDARDCASE', 'IFCSPATIALZONE', 'IFCEXTERNALSPATIALELEMENT']);
const CIRCLE_SIDES = 24;

// text: the IFC file's text. {elements: [{id, guid, type, name, storey, triangles: Float64Array
// (x, y, z of three corners each, m)}], unit (m per file unit), skipped: {type: count}, count}.
export function readIfc(text, { types = null } = {}) {
  const E = parseStep(text);
  const get = (v) => (v && v.ref !== undefined ? E.get(v.ref) : null);
  const skipped = {};
  const skip = (type) => { skipped[type] = (skipped[type] || 0) + 1; };
  // The length unit.
  let unit = 1;
  for (const [, e] of E) {
    if (e.type === 'IFCSIUNIT' && e.args[1] && e.args[1].enum === 'LENGTHUNIT') {
      const prefix = e.args[2] && e.args[2].enum;
      unit = { MILLI: 1e-3, CENTI: 1e-2, DECI: 1e-1, KILO: 1e3 }[prefix] || 1;
    }
    if (e.type === 'IFCCONVERSIONBASEDUNIT' && e.args[1] && e.args[1].enum === 'LENGTHUNIT') {
      const name = String(e.args[2] || '').toUpperCase();
      if (name.includes('FOOT') || name === 'FT') unit = 0.3048;
      else if (name.includes('INCH')) unit = 0.0254;
    }
  }
  // Which assignment wins when both appear: the project's (IfcUnitAssignment in IfcProject).
  for (const [, e] of E) {
    if (e.type !== 'IFCPROJECT') continue;
    const ua = get(e.args[8]);
    for (const u of (ua && ua.args[0]) || []) {
      const ue = get(u);
      if (!ue) continue;
      if (ue.type === 'IFCSIUNIT' && ue.args[1] && ue.args[1].enum === 'LENGTHUNIT') unit = { MILLI: 1e-3, CENTI: 1e-2, DECI: 1e-1, KILO: 1e3 }[ue.args[2] && ue.args[2].enum] || 1;
    }
  }
  const pt = (v) => { const e = get(v); return e ? [0, 1, 2].map((k) => (e.args[0][k] || 0)) : [0, 0, 0]; };
  const dir = (v, fallback) => { const e = get(v); return e ? [0, 1, 2].map((k) => (e.args[0][k] || 0)) : fallback; };
  // Placements, in file units.
  const axis3 = (v) => {
    const e = get(v);
    if (!e) return IDENTITY;
    return frame(pt(e.args[0]), dir(e.args[1], [0, 0, 1]), dir(e.args[2], [1, 0, 0]));
  };
  const axis2 = (v) => {
    const e = get(v);
    if (!e) return IDENTITY;
    const o = pt(e.args[0]), x = dir(e.args[1], [1, 0, 0]);
    return frame([o[0], o[1], 0], [0, 0, 1], [x[0], x[1], 0]);
  };
  const placements = new Map();
  const placement = (v, depth = 0) => {
    const e = get(v);
    if (!e || depth > 64) return IDENTITY;
    if (placements.has(v.ref)) return placements.get(v.ref);
    let m = IDENTITY;
    if (e.type === 'IFCLOCALPLACEMENT') m = multiply(e.args[0] ? placement(e.args[0], depth + 1) : IDENTITY, axis3(e.args[1]));
    placements.set(v.ref, m);
    return m;
  };
  // A curve's points (2-D, file units).
  const curve2 = (v) => {
    const e = get(v);
    if (!e) return null;
    if (e.type === 'IFCPOLYLINE') return e.args[0].map((p) => { const q = pt(p); return [q[0], q[1]]; });
    if (e.type === 'IFCINDEXEDPOLYCURVE') {
      const list = get(e.args[0]);
      return list ? list.args[0].map((p) => [p[0], p[1]]) : null;
    }
    if (e.type === 'IFCCOMPOSITECURVE') {
      const out = [];
      for (const seg of e.args[0]) {
        const s = get(seg);
        const c = s && curve2(s.args[2]);
        if (!c) return null;
        const pts = s.args[1] && s.args[1].enum === 'F' ? c.slice().reverse() : c;
        for (const p of pts) if (!out.length || Math.hypot(p[0] - out[out.length - 1][0], p[1] - out[out.length - 1][1]) > 1e-9) out.push(p);
      }
      return out;
    }
    skip(e.type);
    return null;
  };
  const closed = (c) => {
    if (c && c.length > 1 && Math.hypot(c[0][0] - c[c.length - 1][0], c[0][1] - c[c.length - 1][1]) < 1e-9) return c.slice(0, -1);
    return c;
  };
  // A profile: {outer: [[x, y], ...], inner: [...]} in file units.
  const profile = (v) => {
    const e = get(v);
    if (!e) return null;
    const place = (pts, pos) => { if (!pos) return pts; const m = axis2(pos); return pts.map(([x, y]) => { const p = transformPoint(m, [x, y, 0]); return [p[0], p[1]]; }); };
    switch (e.type) {
      case 'IFCRECTANGLEPROFILEDEF': {
        const hx = e.args[3] / 2, hy = e.args[4] / 2;
        return { outer: place([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], e.args[2]), inner: [] };
      }
      case 'IFCCIRCLEPROFILEDEF':
      case 'IFCCIRCLEHOLLOWPROFILEDEF': {
        const r = e.args[3];
        const ring = (rr) => [...Array(CIRCLE_SIDES).keys()].map((k) => [rr * Math.cos((2 * Math.PI * k) / CIRCLE_SIDES), rr * Math.sin((2 * Math.PI * k) / CIRCLE_SIDES)]);
        return { outer: place(ring(r), e.args[2]), inner: e.type === 'IFCCIRCLEHOLLOWPROFILEDEF' ? [place(ring(r - e.args[4]), e.args[2])] : [] };
      }
      case 'IFCARBITRARYCLOSEDPROFILEDEF': {
        const c = closed(curve2(e.args[2]));
        return c && c.length >= 3 ? { outer: c, inner: [] } : null;
      }
      case 'IFCARBITRARYPROFILEDEFWITHVOIDS': {
        const c = closed(curve2(e.args[2]));
        return c && c.length >= 3 ? { outer: c, inner: (e.args[3] || []).map((iv) => closed(curve2(iv))).filter((x) => x && x.length >= 3) } : null;
      }
      default:
        skip(e.type);
        return null;
    }
  };
  // A representation item's triangles (file units, in `m`), pushed to `out`.
  const item = (v, m, out, depth = 0) => {
    const e = get(v);
    if (!e || depth > 16) return;
    const push = (a, b, c) => { out.push(...transformPoint(m, a), ...transformPoint(m, b), ...transformPoint(m, c)); };
    const polygon = (pts, holes = []) => {
      const all = [...pts, ...holes.flat()];
      for (const [i, j, k] of triangulate3(pts, holes)) push(all[i], all[j], all[k]);
    };
    switch (e.type) {
      case 'IFCEXTRUDEDAREASOLID': {
        const p = profile(e.args[0]);
        if (!p) return;
        const mm = multiply(m, axis3(e.args[1]));
        const d = dir(e.args[2], [0, 0, 1]), depthD = e.args[3];
        const l = Math.hypot(...d) || 1, off = d.map((c) => (c / l) * depthD);
        const pushM = (a, b, c) => { out.push(...transformPoint(mm, a), ...transformPoint(mm, b), ...transformPoint(mm, c)); };
        const top = (q) => [q[0] + off[0], q[1] + off[1], off[2]];
        const all = [...p.outer, ...p.inner.flat()];
        for (const [i, j, k] of triangulate(p.outer, p.inner)) {
          pushM([...all[i], 0], [...all[k], 0], [...all[j], 0]);
          pushM(top(all[i]), top(all[j]), top(all[k]));
        }
        for (const ring of [p.outer, ...p.inner]) {
          for (let i = 0; i < ring.length; i++) {
            const a = ring[i], b = ring[(i + 1) % ring.length];
            pushM([...a, 0], [...b, 0], top(b));
            pushM([...a, 0], top(b), top(a));
          }
        }
        return;
      }
      case 'IFCFACETEDBREP':
      case 'IFCFACETEDBREPWITHVOIDS': {
        const shell = get(e.args[0]);
        for (const f of (shell && shell.args[0]) || []) face(f, polygon);
        return;
      }
      case 'IFCFACEBASEDSURFACEMODEL':
      case 'IFCSHELLBASEDSURFACEMODEL': {
        for (const s of e.args[0] || []) {
          const shell = get(s);
          for (const f of (shell && shell.args[0]) || []) face(f, polygon);
        }
        return;
      }
      case 'IFCTRIANGULATEDFACESET': {
        const list = get(e.args[0]);
        if (!list) return;
        const xyz = list.args[0];
        for (const t of e.args[3] || []) if (xyz[t[0] - 1] && xyz[t[1] - 1] && xyz[t[2] - 1]) push(xyz[t[0] - 1], xyz[t[1] - 1], xyz[t[2] - 1]);
        return;
      }
      case 'IFCPOLYGONALFACESET': {
        const list = get(e.args[0]);
        if (!list) return;
        const xyz = list.args[0];
        for (const fv of e.args[2] || []) {
          const f = get(fv);
          if (!f) continue;
          const pts = (f.args[0] || []).map((k) => xyz[k - 1]).filter(Boolean);
          polygon(pts);
        }
        return;
      }
      case 'IFCMAPPEDITEM': {
        const map = get(e.args[0]), target = get(e.args[1]);
        if (!map) return;
        let t = IDENTITY;
        if (target) {
          // IfcCartesianTransformationOperator3D(Axis1, Axis2, LocalOrigin, Scale, Axis3)
          const x = dir(target.args[0], [1, 0, 0]), z = dir(target.args[4], [0, 0, 1]);
          t = frame(pt(target.args[2]), z, x);
          const s = Number.isFinite(target.args[3]) ? target.args[3] : 1;
          if (s !== 1) t = t.map((c, k) => (k < 12 && k % 4 !== 3 ? c * s : c));
        }
        const rep = get(map.args[1]);
        const mm = multiply(m, multiply(t, axis3(map.args[0])));
        for (const it of (rep && rep.args[3]) || []) item(it, mm, out, depth + 1);
        return;
      }
      case 'IFCBOOLEANCLIPPINGRESULT':
      case 'IFCBOOLEANRESULT': {
        // A difference with a half space (a wall cut under a roof): the first operand cut by its
        // plane (of a bounded one, only within its bound); any other boolean: the first operand.
        const cut = get(e.args[2]);
        const plane = cut && (cut.type === 'IFCHALFSPACESOLID' || cut.type === 'IFCPOLYGONALBOUNDEDHALFSPACE') && get(cut.args[0]);
        if (!(e.args[0] && e.args[0].enum === 'DIFFERENCE' && plane && plane.type === 'IFCPLANE')) {
          item(e.args[1], m, out, depth + 1);
          return;
        }
        const first = [];
        item(e.args[1], m, first, depth + 1);
        const pm = multiply(m, axis3(plane.args[0]));
        const o = [pm[12], pm[13], pm[14]], n = [pm[8], pm[9], pm[10]];
        // The agreement flag true: the normal points away from the half space, which is taken away.
        const keep = cut.args[1] && cut.args[1].enum === 'F' ? -1 : 1;
        if (cut.type !== 'IFCPOLYGONALBOUNDEDHALFSPACE') {
          clipTriangles(first, o, n, keep, out);
          return;
        }
        // Bounded: what lies in the half space is taken away only inside the bound (a polygon in
        // the plane of its Position, run along that frame's z).
        const bound = closed(curve2(cut.args[3]));
        if (!bound || bound.length < 3) { clipTriangles(first, o, n, keep, out); return; }
        clipTriangles(first, o, n, keep, out);
        const away = [];
        clipTriangles(first, o, n, -keep, away);
        const bm = multiply(m, axis3(cut.args[2]));
        // World to the bound's frame (its axes are orthonormal: the transpose).
        const toBound = ([x, y, z]) => {
          const dx = x - bm[12], dy = y - bm[13], dz = z - bm[14];
          return [bm[0] * dx + bm[1] * dy + bm[2] * dz, bm[4] * dx + bm[5] * dy + bm[6] * dz];
        };
        const inBound = (q) => {
          let inside = false;
          for (let i = 0, j = bound.length - 1; i < bound.length; j = i++) {
            const [xi, yi] = bound[i], [xj, yj] = bound[j];
            if ((yi > q[1]) !== (yj > q[1]) && q[0] < xi + ((q[1] - yi) * (xj - xi)) / (yj - yi)) inside = !inside;
          }
          return inside;
        };
        // The pieces in the half space, split until small, kept when outside the bound.
        const small = 0.1 / unit;
        const split = (a, b, c, level) => {
          const ab = Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]), bc = Math.hypot(b[0] - c[0], b[1] - c[1], b[2] - c[2]), ca = Math.hypot(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
          if (Math.max(ab, bc, ca) > small && level < 12) {
            const mid = (p, q) => [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2];
            if (ab >= bc && ab >= ca) { const d = mid(a, b); split(a, d, c, level + 1); split(d, b, c, level + 1); }
            else if (bc >= ca) { const d = mid(b, c); split(a, b, d, level + 1); split(a, d, c, level + 1); }
            else { const d = mid(c, a); split(a, b, d, level + 1); split(d, b, c, level + 1); }
            return;
          }
          const centre = [(a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3];
          if (!inBound(toBound(centre))) out.push(...a, ...b, ...c);
        };
        for (let t = 0; t + 8 < away.length; t += 9) {
          split([away[t], away[t + 1], away[t + 2]], [away[t + 3], away[t + 4], away[t + 5]], [away[t + 6], away[t + 7], away[t + 8]], 0);
        }
        return;
      }
      default:
        skip(e.type);
    }
  };
  const face = (fv, polygon) => {
    const f = get(fv);
    if (!f) return;
    // The outer bound, and the others as holes in it.
    const bounds = (f.args[0] || []).map(get).filter(Boolean);
    const outer = bounds.find((b) => b.type === 'IFCFACEOUTERBOUND') || bounds[0];
    const loop = outer && get(outer.args[0]);
    if (!loop || loop.type !== 'IFCPOLYLOOP') return;
    const holes = bounds.filter((b) => b !== outer).map((b) => get(b.args[0])).filter((l) => l && l.type === 'IFCPOLYLOOP').map((l) => l.args[0].map(pt));
    polygon(loop.args[0].map(pt), holes);
  };
  // Which storey holds each element.
  const storeyOf = new Map();
  for (const [, e] of E) {
    if (e.type !== 'IFCRELCONTAINEDINSPATIALSTRUCTURE') continue;
    const s = get(e.args[5]);
    if (!s) continue;
    for (const r of e.args[4] || []) storeyOf.set(r.ref, s.args[2] || '');
  }
  const elements = [];
  for (const [id, e] of E) {
    if (NOT_ELEMENTS.has(e.type) || (types && !types.has(e.type))) continue;
    const a = e.args;
    const place = get(a[5]), shape = get(a[6]);
    // No placement (it is optional) places the body in the world frame.
    if ((place && place.type !== 'IFCLOCALPLACEMENT') || !shape || shape.type !== 'IFCPRODUCTDEFINITIONSHAPE') continue;
    const reps = (shape.args[2] || []).map(get).filter(Boolean);
    const body = reps.find((r) => String(r.args[1] || '').toUpperCase() === 'BODY') ||
      reps.find((r) => !['AXIS', 'BOX', 'FOOTPRINT', 'ANNOTATION', 'PROFILE'].includes(String(r.args[1] || '').toUpperCase()));
    if (!body) continue;
    const m = placement(a[5]);
    const out = [];
    for (const it of body.args[3] || []) item(it, m, out);
    if (!out.length) continue;
    const triangles = new Float64Array(out.length);
    for (let k = 0; k < out.length; k++) triangles[k] = out[k] * unit;
    elements.push({ id, guid: typeof a[0] === 'string' ? a[0] : '', type: e.type, name: typeof a[2] === 'string' ? a[2] : '', storey: storeyOf.get(id) || '', triangles });
  }
  return { elements, unit, skipped, count: E.size };
}
