// Places the browser's map on the globe from a bag's sensor_msgs/msg/NavSatFix, and writes the
// Autoware files that need it: map_projector_info.yaml and a lanelet2 map of the driven path.
//
// The map is moved into the local east-north-up frame of the first usable fix as graph_based_slam
// does with GNSS (gnss_geometry.hpp geodeticToEnu, gnss_alignment.hpp estimatePlanarAlignment): a
// planar rigid fit (yaw + translation) of the trajectory to the fixes; heights are left as they
// are. map_projector_info.yaml is map_saver.hpp's projectorInfoYaml. The lanelet2 map follows
// scripts/simple_lanelet2_generator.py (lane boundaries offset from the trajectory, lanelets of 25
// points sharing their end nodes, ele / local_x / local_y tags), with the path resampled linearly
// instead of by a B-spline.

const A = 6378137.0;
const F = 1.0 / 298.257223563;
const E2 = 2.0 * F - F * F;
const DEG = Math.PI / 180;

function radii(latDeg) {
  const s = Math.sin(latDeg * DEG);
  const curvature = 1.0 - E2 * s * s;
  return { prime: A / Math.sqrt(curvature), meridian: A * (1.0 - E2) / Math.pow(curvature, 1.5) };
}

// gnss_geometry.hpp geodeticToEnu: [east, north, up] of a fix about origin { latitude, longitude, altitude }.
export function geodeticToEnu(lat, lon, alt, origin) {
  const { prime, meridian } = radii(origin.latitude);
  return [
    (lon - origin.longitude) * DEG * prime * Math.cos(origin.latitude * DEG),
    (lat - origin.latitude) * DEG * meridian,
    alt - (origin.altitude || 0),
  ];
}

// Its inverse (simple_lanelet2_generator.py local_to_wgs84): [lat, lon] of an ENU offset.
export function enuToGeodetic(east, north, origin) {
  const { prime, meridian } = radii(origin.latitude);
  return [
    origin.latitude + north / meridian / DEG,
    origin.longitude + east / (prime * Math.cos(origin.latitude * DEG)) / DEG,
  ];
}

// As graph_based_slam's isUsableGeodeticFix, and a fix (status >= 0).
export function usableFix(f) {
  if (!(f.status >= 0)) return false;
  if (![f.latitude, f.longitude, f.altitude].every(Number.isFinite)) return false;
  if (f.latitude < -90 || f.latitude > 90 || f.longitude < -180 || f.longitude > 180) return false;
  return Math.abs(f.latitude) >= 1e-6 || Math.abs(f.longitude) >= 1e-6;
}

// gnss_alignment.hpp estimatePlanarAlignment: enu_xy = R(yaw) * odom_xy + translation.
export function estimatePlanarAlignment(odomXy, enuXy, minPairs = 10, minBaselineM = 5.0) {
  const result = { valid: false, yaw: 0, tx: 0, ty: 0, baseline: 0, rms: 0 };
  const n = Math.min(odomXy.length, enuXy.length);
  if (n < Math.max(minPairs, 2)) return result;
  let ox = 0, oy = 0, ex = 0, ey = 0;
  for (let i = 0; i < n; i++) { ox += odomXy[i][0]; oy += odomXy[i][1]; ex += enuXy[i][0]; ey += enuXy[i][1]; }
  ox /= n; oy /= n; ex /= n; ey /= n;
  let maxDevSq = 0;
  let c00 = 0, c01 = 0, c10 = 0, c11 = 0;
  for (let i = 0; i < n; i++) {
    const odx = odomXy[i][0] - ox, ody = odomXy[i][1] - oy;
    const edx = enuXy[i][0] - ex, edy = enuXy[i][1] - ey;
    c00 += edx * odx; c01 += edx * ody; c10 += edy * odx; c11 += edy * ody;
    maxDevSq = Math.max(maxDevSq, odx * odx + ody * ody);
  }
  result.baseline = 2.0 * Math.sqrt(maxDevSq);
  if (result.baseline < minBaselineM) return result;
  const s = c10 - c01;
  const c = c00 + c11;
  if (s === 0 && c === 0) return result;
  result.yaw = Math.atan2(s, c);
  const cy = Math.cos(result.yaw), sy = Math.sin(result.yaw);
  result.tx = ex - (cy * ox - sy * oy);
  result.ty = ey - (sy * ox + cy * oy);
  let sq = 0;
  for (let i = 0; i < n; i++) {
    const mx = cy * odomXy[i][0] - sy * odomXy[i][1] + result.tx;
    const my = sy * odomXy[i][0] + cy * odomXy[i][1] + result.ty;
    sq += (mx - enuXy[i][0]) ** 2 + (my - enuXy[i][1]) ** 2;
  }
  result.rms = Math.sqrt(sq / n);
  result.valid = true;
  return result;
}

// The trajectory's position at time t, linearly interpolated between poses at most maxGap apart.
function positionAt(times, xyz, count, t, maxGap) {
  let lo = 0, hi = count - 1;
  if (count < 2 || t < times[0] || t > times[hi]) return null;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid; else hi = mid;
  }
  const dt = times[hi] - times[lo];
  if (dt > maxGap) return null;
  const w = dt > 0 ? (t - times[lo]) / dt : 0;
  return [0, 1, 2].map((k) => xyz[lo * 3 + k] + w * (xyz[hi * 3 + k] - xyz[lo * 3 + k]));
}

// Fit the trajectory (times, xyz [x,y,z,...], count) to the fixes [{ t, latitude, longitude,
// altitude, status }]. Returns { valid, origin, yaw, tx, ty, rms, baseline, pairs, reason }:
// the origin is the first usable fix, and (x, y) -> R(yaw) (x, y) + (tx, ty) maps the map into
// its east-north frame. reason: no_fix, few_pairs (fixes outside the trajectory) or short (the
// track is too short to tell the heading).
export function alignToGnss(fixes, times, xyz, count, options = {}) {
  const { minPairs = 10, minBaselineM = 5.0, maxGap = 0.5 } = options;
  const usable = fixes.filter(usableFix);
  if (!usable.length) return { valid: false, reason: 'no_fix', pairs: 0 };
  const first = usable[0];
  const origin = { latitude: first.latitude, longitude: first.longitude, altitude: first.altitude };
  const odomXy = [];
  const enuXy = [];
  for (const f of usable) {
    const p = positionAt(times, xyz, count, f.t, maxGap);
    if (!p) continue;
    odomXy.push([p[0], p[1]]);
    enuXy.push(geodeticToEnu(f.latitude, f.longitude, f.altitude, origin).slice(0, 2));
  }
  const fit = estimatePlanarAlignment(odomXy, enuXy, minPairs, minBaselineM);
  const reason = fit.valid ? '' : odomXy.length < Math.max(minPairs, 2) ? 'few_pairs' : 'short';
  return { ...fit, origin, pairs: odomXy.length, reason };
}

// Points [x, y, z, ...] moved by an alignment {yaw, tx, ty, tz (optional, 0)}: a Float64Array copy,
// so that large saved coordinates (a projected frame from ground control points) keep their
// millimetres.
export function transformPoints(points, align) {
  const out = new Float64Array(points.length);
  const c = Math.cos(align.yaw), s = Math.sin(align.yaw), tz = align.tz || 0;
  for (let i = 0; i < points.length; i += 3) {
    const x = points[i], y = points[i + 1];
    out[i] = c * x - s * y + align.tx;
    out[i + 1] = s * x + c * y + align.ty;
    out[i + 2] = points[i + 2] + tz;
  }
  return out;
}

// Points about a round local origin (whole kilometres) when they lie far from zero, as in a
// projected frame from ground control points: grids numbering their cells (site_plan.js,
// classify.js) keep their numbers small, and 32-bit floats keep the millimetres. {points, ox, oy}:
// the points less (ox, oy, 0), a Float32Array copy, or the points themselves when near zero.
export function aboutLocalOrigin(points) {
  let k = 0;
  while (k < points.length && !(Number.isFinite(points[k]) && Number.isFinite(points[k + 1]))) k += 3;
  const ox = k < points.length ? Math.round(points[k] / 1000) * 1000 : 0;
  const oy = k < points.length ? Math.round(points[k + 1] / 1000) * 1000 : 0;
  if (!ox && !oy) return { points, ox, oy };
  const out = new Float32Array(points.length);
  for (let i = 0; i < points.length; i += 3) { out[i] = points[i] - ox; out[i + 1] = points[i + 1] - oy; out[i + 2] = points[i + 2]; }
  return { points: out, ox, oy };
}

// One point [x, y, z] moved by an alignment, and moved back.
export function placePoint(align, x, y, z = 0) {
  const c = Math.cos(align.yaw), s = Math.sin(align.yaw);
  return [c * x - s * y + align.tx, s * x + c * y + align.ty, z + (align.tz || 0)];
}
export function unplacePoint(align, x, y, z = 0) {
  const c = Math.cos(align.yaw), s = Math.sin(align.yaw), dx = x - align.tx, dy = y - align.ty;
  return [c * dx + s * dy, -s * dx + c * dy, z - (align.tz || 0)];
}

// map_saver.hpp projectorInfoYaml: LocalCartesian about the GNSS origin, or Local without one.
export function projectorInfoYaml(origin) {
  if (!origin) return 'projector_type: Local\n';
  return 'projector_type: LocalCartesian\nvertical_datum: WGS84\nmap_origin:\n' +
    `  latitude: ${origin.latitude.toFixed(10)}\n  longitude: ${origin.longitude.toFixed(10)}\n`;
}

// The path [[x, y, z], ...] resampled every `resolution` metres along its length.
function resample(path, resolution) {
  const pts = path.filter((p, i) => i === 0 || Math.hypot(p[0] - path[i - 1][0], p[1] - path[i - 1][1], p[2] - path[i - 1][2]) > 1e-6);
  const cum = [0];
  for (let i = 1; i < pts.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2]));
  }
  const total = cum[cum.length - 1];
  if (pts.length < 2 || total < resolution) return pts;
  const n = Math.max(Math.floor(total / resolution), 2);
  const out = [];
  let j = 0;
  for (let k = 0; k < n; k++) {
    const d = total * k / (n - 1);
    while (j < pts.length - 2 && cum[j + 1] < d) j += 1;
    const seg = cum[j + 1] - cum[j];
    const w = seg > 0 ? Math.min(1, Math.max(0, (d - cum[j]) / seg)) : 0;
    out.push([0, 1, 2].map((a) => pts[j][a] + w * (pts[j + 1][a] - pts[j][a])));
  }
  return out;
}

// A lanelet2 map (OSM XML) of a lane along the path [[x, y, z], ...] in map coordinates: as
// simple_lanelet2_generator.py with its defaults (3.5 m lane, 1 m spacing, 10 km/h, 25 points per
// lanelet). Without a GNSS origin the nodes sit about 0, 0 and Autoware reads their local_x/local_y
// (projector_type: Local). options.from / options.to (0-1) keep only that share of the path's
// length (the page's lane editor). Returns { xml, nodes, lanelets, left, right } (the boundaries
// as [[x, y, z]]; xml null when the kept path is too short).
export function lanelet2Osm(path, origin = null, options = {}) {
  const { laneWidth = 3.5, resolution = 1.0, speedLimit = 10, segmentLength = 25, from = 0, to = 1 } = options;
  const center = resample(trimPath(path, from, to), resolution);
  if (center.length < 2) return { xml: null, nodes: 0, lanelets: 0, left: [], right: [] };
  const half = laneWidth / 2;
  const left = [];
  const right = [];
  for (let i = 0; i < center.length; i++) {
    const a = center[Math.max(0, i - 1)];
    const b = center[Math.min(center.length - 1, i + 1)];
    let tx = b[0] - a[0], ty = b[1] - a[1];
    const norm = Math.hypot(tx, ty) || 1;
    tx /= norm; ty /= norm;
    left.push([center[i][0] - ty * half, center[i][1] + tx * half, center[i][2]]);
    right.push([center[i][0] + ty * half, center[i][1] - tx * half, center[i][2]]);
  }
  const geo = origin || { latitude: 0, longitude: 0 };
  const lines = ['<?xml version="1.0" encoding="UTF-8"?>',
    '<osm version="0.6" generator="lidarslam_browser">', '  <MetaInfo format_version="1" map_version="1" />'];
  let nid = 0;
  const leftIds = [];
  const rightIds = [];
  for (let i = 0; i < center.length; i++) {
    for (const [side, ids] of [[left, leftIds], [right, rightIds]]) {
      nid += 1;
      const [lat, lon] = enuToGeodetic(side[i][0], side[i][1], geo);
      lines.push(`  <node id="${nid}" visible="true" lat="${lat.toFixed(10)}" lon="${lon.toFixed(10)}">`,
        `    <tag k="ele" v="${side[i][2].toFixed(4)}" />`,
        `    <tag k="local_x" v="${side[i][0].toFixed(4)}" />`,
        `    <tag k="local_y" v="${side[i][1].toFixed(4)}" />`, '  </node>');
      ids.push(nid);
    }
  }
  const n = center.length;
  const segments = Math.max(1, Math.floor((n - 1) / segmentLength));
  const relations = [];
  let wayId = 10000;
  let relId = 20000;
  for (let seg = 0; seg < segments; seg++) {
    const start = seg * segmentLength;
    const end = seg === segments - 1 ? n - 1 : Math.min(start + segmentLength, n - 1);
    const ways = [];
    for (const ids of [leftIds, rightIds]) {
      wayId += 1;
      ways.push(wayId);
      lines.push(`  <way id="${wayId}" visible="true">`);
      for (let i = start; i <= end; i++) lines.push(`    <nd ref="${ids[i]}" />`);
      lines.push('    <tag k="type" v="line_thin" />', '    <tag k="subtype" v="solid" />', '  </way>');
    }
    relId += 1;
    relations.push(`  <relation id="${relId}" visible="true">`,
      `    <member type="way" ref="${ways[0]}" role="left" />`,
      `    <member type="way" ref="${ways[1]}" role="right" />`,
      '    <tag k="type" v="lanelet" />', '    <tag k="subtype" v="road" />',
      `    <tag k="speed_limit" v="${speedLimit}" />`, '    <tag k="location" v="urban" />',
      '    <tag k="one_way" v="yes" />', '    <tag k="participant:vehicle" v="yes" />', '  </relation>');
  }
  lines.push(...relations, '</osm>', '');
  return { xml: lines.join('\n'), nodes: nid, lanelets: segments, left, right };
}

// The part of a path between fractions `from` and `to` of its length (interpolated ends).
export function trimPath(path, from = 0, to = 1) {
  if (path.length < 2 || (from <= 0 && to >= 1)) return path;
  const cum = [0];
  for (let i = 1; i < path.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1], path[i][2] - path[i - 1][2]));
  }
  const total = cum[cum.length - 1];
  const a = Math.max(0, Math.min(from, to)) * total;
  const b = Math.min(1, Math.max(from, to)) * total;
  const at = (d) => {
    let i = 1;
    while (i < path.length - 1 && cum[i] < d) i++;
    const seg = cum[i] - cum[i - 1];
    const w = seg > 0 ? (d - cum[i - 1]) / seg : 0;
    return [0, 1, 2].map((k) => path[i - 1][k] + w * (path[i][k] - path[i - 1][k]));
  };
  const out = [at(a)];
  for (let i = 0; i < path.length; i++) if (cum[i] > a && cum[i] < b) out.push(path[i]);
  out.push(at(b));
  return out;
}

// The ways of a lanelet2 map (OSM XML) as polylines [[x, y, z], ...] in map coordinates, for the
// page's preview: nodes by their local_x / local_y / ele tags, else their lat / lon about origin.
export function lanelet2Lines(xml, origin = null) {
  const nodes = new Map();
  for (const m of xml.matchAll(/<node\b([^>]*?)(\/>|>([\s\S]*?)<\/node>)/g)) {
    const attr = (name) => (new RegExp(`\\b${name}="([^"]*)"`)).exec(m[1]);
    const tag = (k) => m[3] && (new RegExp(`<tag k="${k}" v="([^"]*)"`)).exec(m[3]);
    const id = attr('id');
    if (!id) continue;
    const lx = tag('local_x'), ly = tag('local_y'), ele = tag('ele');
    let p = null;
    if (lx && ly) p = [Number(lx[1]), Number(ly[1]), ele ? Number(ele[1]) : 0];
    else if (origin && attr('lat') && attr('lon')) {
      const e = geodeticToEnu(Number(attr('lat')[1]), Number(attr('lon')[1]), 0, { ...origin, altitude: 0 });
      p = [e[0], e[1], ele ? Number(ele[1]) : 0];
    }
    if (p && p.every(Number.isFinite)) nodes.set(id[1], p);
  }
  const lines = [];
  for (const m of xml.matchAll(/<way\b[^>]*>([\s\S]*?)<\/way>/g)) {
    const line = [...m[1].matchAll(/<nd ref="([^"]+)"/g)].map((r) => nodes.get(r[1])).filter(Boolean);
    if (line.length > 1) lines.push(line);
  }
  return lines;
}
