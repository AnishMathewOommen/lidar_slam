// What a tree or a pole is like, from its points in the map (poles.js finds them): the stem's
// diameter at breast height, its lean, the height, and a tree's crown. Pure JavaScript:
// web/tree_structure_check.mjs runs it in Node.
//
// - Stem: the points in a `slice` thick layer at a height, within `trunkReach` of the stem's axis,
//   fitted by a circle (algebraic, then geometric, the points farther than 2.5 times the misfit left
//   out). A map seen from a road holds only the near side of a trunk: the fit is kept when the points
//   span at least `minArc` degrees round it, and the arc is told.
// - Diameter at breast height (DBH): the circle at `breast` (1.3 m) above the ground.
// - Lean: the circles' centres from `axisFrom` to `axisTo`, every `axisStep`, each looked for close
//   to the one below and about as thick; a line through them (height against x and y) tilts from the
//   vertical by the lean, towards its azimuth (degrees from +x towards +y), told only when the
//   centres lie on it.
// - Height: the highest point of the tree (or pole) above the ground at its stem.
// - Crown (a tree's): its points from the crown base up, the crown base being the lowest `layer`
//   above `stemTop` where points reach `crownOut` beyond the stem. Seen from above: the convex hull's
//   area, and its diameter (the mean of its widths along the hull's two main axes); the volume adds
//   up each layer's hull area.

export const TREE_DEFAULTS = {
  breast: 1.3,       // m above the ground
  slice: 0.2,        // m, a layer of the stem
  trunkReach: 0.7,   // m, from the axis: the points of the stem
  minPoints: 8,      // in a layer, for a circle
  minArc: 90,        // degrees round the stem the points span, for a circle
  maxRadius: 1.0,    // m
  axisFrom: 0.5,     // m above the ground: the centres for the lean
  axisTo: 2.5,
  axisStep: 0.25,
  follow: 0.15,      // m of the stem's centre moving, for each metre up (8.5°)
  sameRadius: 0.3,   // the layers' radii within this part of each other
  leanFit: 0.03,     // m: the centres within this of the lean's line (rms)
  layer: 0.5,        // m, the crown's layers
  stemTop: 1.0,      // m: the crown starts above this
  crownOut: 1.0,     // m beyond the stem's radius: a layer reaching this is crown
  minCrownPoints: 20,
};

// Circle through 2-D points (flat [x, y, ...]): {cx, cy, r, rms, arc (degrees), n} or null. A twig or
// a leaf beside the stem would pull a least-squares circle away, so the circle is first the one
// through three of the points that most points lie near (`tolerance`), tried over `tries` threes
// picked the same way each time; then those points are fitted, the farther than 2.5 times the misfit
// left out.
export function fitCircle(xy, { tolerance = 0.015, tries = 300 } = {}) {
  const all = [];
  for (let i = 0; i + 1 < xy.length; i += 2) all.push([xy[i], xy[i + 1]]);
  if (all.length < 3) return null;
  let best = null, bestCount = 0, seed = 12345;
  const pick = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) % all.length);
  for (let t = 0; t < tries; t++) {
    const c = through(all[pick()], all[pick()], all[pick()]);
    if (!c || c.r > 5) continue;
    let count = 0;
    for (const [x, y] of all) if (Math.abs(Math.hypot(x - c.cx, y - c.cy) - c.r) <= tolerance) count++;
    if (count > bestCount) { best = c; bestCount = count; }
  }
  let pts = best ? all.filter(([x, y]) => Math.abs(Math.hypot(x - best.cx, y - best.cy) - best.r) <= 2 * tolerance) : all;
  if (pts.length < 3) return null;
  let c = best && refine(pts, best);
  for (let round = 0; round < 3; round++) {
    if (!c) { c = kasa(pts); if (!c) return null; c = refine(pts, c); }
    const res = pts.map(([x, y]) => Math.abs(Math.hypot(x - c.cx, y - c.cy) - c.r));
    const rms = Math.sqrt(res.reduce((a, d) => a + d * d, 0) / res.length);
    c.rms = rms;
    const keep = pts.filter((_, i) => res[i] <= Math.max(2.5 * rms, 0.005));
    if (keep.length === pts.length || keep.length < 3) break;
    pts = keep;
    c = refine(pts, c);
  }
  // The arc the points span round the centre: 360 less the widest gap between their angles.
  const angles = pts.map(([x, y]) => Math.atan2(y - c.cy, x - c.cx)).sort((a, b) => a - b);
  let gap = angles[0] + 2 * Math.PI - angles[angles.length - 1];
  for (let i = 1; i < angles.length; i++) gap = Math.max(gap, angles[i] - angles[i - 1]);
  return { ...c, arc: 360 - (gap * 180) / Math.PI, n: pts.length };
}

// The circle through three points, or null when they are (nearly) in a line.
function through([ax, ay], [bx, by], [cx, cy]) {
  const d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
  if (Math.abs(d) < 1e-12) return null;
  const a2 = ax * ax + ay * ay, b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
  const ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
  const uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
  return { cx: ux, cy: uy, r: Math.hypot(ax - ux, ay - uy) };
}

// Algebraic fit (Kåsa): x² + y² + D x + E y + F = 0, least squares, about the points' mean.
function kasa(pts) {
  let mx = 0, my = 0;
  for (const [x, y] of pts) { mx += x; my += y; }
  mx /= pts.length; my /= pts.length;
  let suu = 0, suv = 0, svv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
  for (const [x, y] of pts) {
    const u = x - mx, v = y - my;
    suu += u * u; suv += u * v; svv += v * v;
    suuu += u * u * u; svvv += v * v * v; suvv += u * v * v; svuu += v * u * u;
  }
  const det = suu * svv - suv * suv;
  if (Math.abs(det) < 1e-12) return null;
  const bu = (suuu + suvv) / 2, bv = (svvv + svuu) / 2;
  const uc = (bu * svv - bv * suv) / det, vc = (svv === 0 ? 0 : (suu * bv - suv * bu) / det);
  const r = Math.sqrt(uc * uc + vc * vc + (suu + svv) / pts.length);
  return { cx: uc + mx, cy: vc + my, r };
}

// Geometric fit (Gauss-Newton on the distances to the circle), from the algebraic one.
function refine(pts, c0) {
  let { cx, cy, r } = c0;
  for (let it = 0; it < 20; it++) {
    // J^T J and J^T e for (cx, cy, r): e_i = d_i - r, d e_i/d cx = -(x - cx)/d_i, ...
    const A = [0, 0, 0, 0, 0, 0], b = [0, 0, 0];
    for (const [x, y] of pts) {
      const dx = x - cx, dy = y - cy, d = Math.hypot(dx, dy) || 1e-9;
      const j = [-dx / d, -dy / d, -1], e = d - r;
      A[0] += j[0] * j[0]; A[1] += j[0] * j[1]; A[2] += j[0] * j[2];
      A[3] += j[1] * j[1]; A[4] += j[1] * j[2]; A[5] += j[2] * j[2];
      b[0] += j[0] * e; b[1] += j[1] * e; b[2] += j[2] * e;
    }
    const step = solve3(A, b);
    if (!step) break;
    cx -= step[0]; cy -= step[1]; r -= step[2];
    if (Math.hypot(step[0], step[1], step[2]) < 1e-7) break;
  }
  return { cx, cy, r: Math.abs(r) };
}

// The symmetric 3x3 system [a0 a1 a2; a1 a3 a4; a2 a4 a5] s = b.
function solve3(A, b) {
  const m = [[A[0], A[1], A[2], b[0]], [A[1], A[3], A[4], b[1]], [A[2], A[4], A[5], b[2]]];
  for (let i = 0; i < 3; i++) {
    let p = i;
    for (let k = i + 1; k < 3; k++) if (Math.abs(m[k][i]) > Math.abs(m[p][i])) p = k;
    if (Math.abs(m[p][i]) < 1e-12) return null;
    [m[i], m[p]] = [m[p], m[i]];
    for (let k = 0; k < 3; k++) {
      if (k === i) continue;
      const f = m[k][i] / m[i][i];
      for (let c = i; c < 4; c++) m[k][c] -= f * m[i][c];
    }
  }
  return [m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]];
}

// Convex hull of 2-D points ([[x, y]]), counter-clockwise (monotone chain).
export function convexHull(pts) {
  const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [], upper = [];
  for (const q of p) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop();
    lower.push(q);
  }
  for (let i = p.length - 1; i >= 0; i--) {
    const q = p[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop();
    upper.push(q);
  }
  return lower.slice(0, -1).concat(upper.slice(0, -1));
}
const hullArea = (h) => {
  let a = 0;
  for (let i = 0; i < h.length; i++) {
    const [x0, y0] = h[i], [x1, y1] = h[(i + 1) % h.length];
    a += x0 * y1 - x1 * y0;
  }
  return Math.abs(a) / 2;
};

// One tree or pole. points: the map (flat xyz); item: findPoles' ({kind, x, y, z, height}); own:
// the indices of its points (growCrowns'); near: the indices of all points (not ground or wall)
// about its stem, for the stem's layers. Returns {dbh, dbhArc, dbhRms, lean, leanAzimuth, height,
// crownBase, crownDiameter, crownArea, crownVolume, stemX, stemY}; a value is null when it could
// not be measured.
export function measureStructure(points, item, own, near, options = {}) {
  const o = { ...TREE_DEFAULTS, ...options };
  const g = item.z;
  const h = (p) => points[3 * p + 2] - g;
  // The stem's circle at a height, near (x, y).
  const circleAt = (z, x, y, reach = o.trunkReach) => {
    const xy = [];
    for (const p of near) {
      const dz = h(p) - z;
      if (dz < -o.slice / 2 || dz >= o.slice / 2) continue;
      const px = points[3 * p], py = points[3 * p + 1];
      if (Math.hypot(px - x, py - y) <= reach) xy.push(px, py);
    }
    if (xy.length / 2 < o.minPoints) return null;
    const c = fitCircle(xy);
    if (!c || c.n < o.minPoints || c.arc < o.minArc || c.r > o.maxRadius || c.r < 0.01) return null;
    if (Math.hypot(c.cx - x, c.cy - y) > reach) return null;
    return c;
  };
  const out = {
    dbh: null, dbhArc: null, dbhRms: null, lean: null, leanAzimuth: null, height: item.height,
    crownBase: null, crownDiameter: null, crownArea: null, crownVolume: null, stemX: item.x, stemY: item.y,
  };
  // The stem's centres up from axisFrom, each looked for about the one below.
  // Once one is found, the next is looked for only close by (its radius and `follow` more, for each
  // metre up), as thick as it within `sameRadius`, so a branch, a sign or a bush beside the
  // stem is not taken for it.
  const centres = [];
  let last = null;
  for (let z = o.axisFrom; z <= o.axisTo + 1e-9; z += o.axisStep) {
    const reach = last ? last.r + o.follow * Math.max(z - last.z, o.axisStep) + 0.05 : o.trunkReach;
    const c = circleAt(z, last ? last.x : item.x, last ? last.y : item.y, reach);
    if (!c) continue;
    if (last && Math.abs(c.r - last.r) > o.sameRadius * last.r + 0.02) continue;
    last = { z, x: c.cx, y: c.cy, r: c.r };
    centres.push(last);
  }
  // DBH: at breast height, about the axis there.
  if (centres.length) {
    const nearest = centres.reduce((a, c) => (Math.abs(c.z - o.breast) < Math.abs(a.z - o.breast) ? c : a));
    const c = circleAt(o.breast, nearest.x, nearest.y, nearest.r + 0.1);
    if (c) {
      out.dbh = 2 * c.r;
      out.dbhArc = c.arc;
      out.dbhRms = c.rms;
      out.stemX = c.cx;
      out.stemY = c.cy;
    }
  }
  // Lean: x and y of the centres against height, by least squares; told when the centres lie on a
  // line (a stem, not circles hopping between a trunk and what stands by it).
  if (centres.length >= 4 && centres[centres.length - 1].z - centres[0].z >= 1) {
    const n = centres.length;
    const mz = centres.reduce((a, c) => a + c.z, 0) / n;
    const mx = centres.reduce((a, c) => a + c.x, 0) / n, my = centres.reduce((a, c) => a + c.y, 0) / n;
    let szz = 0, szx = 0, szy = 0;
    for (const c of centres) { szz += (c.z - mz) ** 2; szx += (c.z - mz) * (c.x - mx); szy += (c.z - mz) * (c.y - my); }
    const bx = szx / szz, by = szy / szz;
    let off = 0;
    for (const c of centres) off += (c.x - mx - bx * (c.z - mz)) ** 2 + (c.y - my - by * (c.z - mz)) ** 2;
    if (Math.sqrt(off / n) <= o.leanFit) {
      out.lean = (Math.atan(Math.hypot(bx, by)) * 180) / Math.PI;
      out.leanAzimuth = ((Math.atan2(by, bx) * 180) / Math.PI + 360) % 360;
    }
  }
  // Height: the highest of its points.
  let top = item.height;
  for (const p of own) top = Math.max(top, h(p));
  out.height = top;
  if (item.kind !== 'tree') return out;
  // The crown: from the lowest layer above stemTop with points beyond the stem.
  const sx = out.stemX, sy = out.stemY;
  const stemR = out.dbh ? out.dbh / 2 : 0.2;
  const layers = new Map();
  for (const p of own) {
    const z = h(p);
    if (z < o.stemTop) continue;
    const k = Math.floor(z / o.layer);
    let l = layers.get(k);
    if (!l) { l = []; layers.set(k, l); }
    l.push(p);
  }
  const ks = [...layers.keys()].sort((a, b) => a - b);
  const reaches = (k) => layers.get(k).filter((p) => Math.hypot(points[3 * p] - sx, points[3 * p + 1] - sy) > stemR + o.crownOut).length >= 3;
  const first = ks.find((k) => reaches(k));
  if (first === undefined) return out;
  const crown = [];
  let volume = 0;
  for (const k of ks) {
    if (k < first) continue;
    const flat = layers.get(k).map((p) => [points[3 * p], points[3 * p + 1]]);
    crown.push(...flat);
    if (flat.length >= 3) volume += hullArea(convexHull(flat)) * o.layer;
  }
  if (crown.length < o.minCrownPoints) return out;
  const hull = convexHull(crown);
  out.crownBase = first * o.layer;
  out.crownArea = hullArea(hull);
  out.crownVolume = volume;
  // The hull's widths along its main axes (of its outline's points).
  let mx = 0, my = 0;
  for (const [x, y] of hull) { mx += x; my += y; }
  mx /= hull.length; my /= hull.length;
  let xx = 0, xy = 0, yy = 0;
  for (const [x, y] of hull) { xx += (x - mx) ** 2; xy += (x - mx) * (y - my); yy += (y - my) ** 2; }
  const angle = 0.5 * Math.atan2(2 * xy, xx - yy);
  const widths = [angle, angle + Math.PI / 2].map((a) => {
    const ux = Math.cos(a), uy = Math.sin(a);
    let lo = Infinity, hi = -Infinity;
    for (const [x, y] of hull) { const d = x * ux + y * uy; lo = Math.min(lo, d); hi = Math.max(hi, d); }
    return hi - lo;
  });
  out.crownDiameter = (widths[0] + widths[1]) / 2;
  return out;
}

// Every item's structure: points, findPoles' items (with members), growCrowns' Map, and the
// classified points (classifyPoints'), whose ground and walls stay out of the stems.
export function measureAll(points, items, crowns, classified, options = {}) {
  const o = { ...TREE_DEFAULTS, ...options };
  const { classes } = classified;
  // Points by 1 m column (not ground, building or noise), for each stem's layers.
  const columns = new Map();
  const key = (i, j) => i * 2097152 + j;
  const count = Math.floor(points.length / 3);
  for (let p = 0; p < count; p++) {
    if (classes[p] === 2 || classes[p] === 6 || classes[p] === 7) continue;
    const k = key(Math.floor(points[3 * p]), Math.floor(points[3 * p + 1]));
    let l = columns.get(k);
    if (!l) { l = []; columns.set(k, l); }
    l.push(p);
  }
  return items.map((it) => {
    const near = [];
    const r = o.trunkReach + 0.3;
    for (let i = Math.floor(it.x - r); i <= Math.floor(it.x + r); i++) {
      for (let j = Math.floor(it.y - r); j <= Math.floor(it.y + r); j++) {
        for (const p of columns.get(key(i, j)) || []) {
          const z = points[3 * p + 2] - it.z;
          if (z >= o.axisFrom - o.slice && z <= o.axisTo + o.slice) near.push(p);
        }
      }
    }
    return measureStructure(points, it, crowns.get(it) || it.members || [], near, o);
  });
}
