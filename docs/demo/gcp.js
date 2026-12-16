// Ground control points: surveyed coordinates of marks visible in the map (targets painted on the
// ground, survey nails, corners), each picked on the map, move the map into the survey's frame (a
// national grid such as the Japanese plane rectangular system, UTM, or a site grid). Points kept as
// check points are left out of the fit and tell its accuracy independently. Pure JavaScript:
// web/gcp_check.mjs runs it in Node.
//
// The fit is a turn about the vertical, a horizontal move and a height shift (the map is level:
// the SLAM odometry is gravity-aligned with the IMU), least squares over the control points. A
// scale is not fitted, only reported (how much the surveyed distances differ from the map's), as
// is each point's residual.

// The coordinates of a CSV (or whitespace-separated) list: "name, X, Y, Z" per line (or "X, Y, Z",
// named by their line), a header line or comments (#) skipped. `northFirst`: X is the northing and
// Y the easting (the Japanese plane rectangular system, and surveying in many countries), else X
// is the easting. [{name, e, n, z}] and the lines that could not be read.
export function parseGcpCsv(text, { northFirst = false } = {}) {
  const points = [], skipped = [];
  text.split(/\r?\n/).forEach((line, k) => {
    const raw = line.replace(/^﻿/, '').trim();
    if (!raw || raw.startsWith('#')) return;
    const cells = raw.split(/\s*[,;\t]\s*|\s+/).filter((c) => c !== '');
    const numbers = cells.map((c) => (/^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$/.test(c) ? Number(c) : NaN));
    let name, xyz;
    if (cells.length >= 4 && numbers.slice(1, 4).every(Number.isFinite)) {
      name = cells[0];
      xyz = numbers.slice(1, 4);
    } else if (cells.length === 3 && numbers.every(Number.isFinite)) {
      name = String(points.length + 1);
      xyz = numbers;
    } else {
      skipped.push(k + 1);
      return;
    }
    const [x, y, z] = xyz;
    points.push({ name, e: northFirst ? y : x, n: northFirst ? x : y, z });
  });
  // A first line of words is a header, not a point that could not be read.
  if (skipped[0] === firstLine(text)) skipped.shift();
  return { points, skipped };
}
function firstLine(text) {
  const lines = text.split(/\r?\n/);
  for (let k = 0; k < lines.length; k++) if (lines[k].trim() && !lines[k].trim().startsWith('#')) return k + 1;
  return 0;
}

// The fit of picked points to their surveyed coordinates. pairs: [{name, map: [x, y, z] (map frame),
// e, n, z, check (a check point: not fitted)}]. With at least two control points 1 m apart:
// {valid, yaw, tx, ty, tz, scalePpm, controls: k, checks: k, residuals: [{name, check, de, dn, dz,
// horizontal}], control: {horizontal, vertical} (RMSE, m), check: {...} | null}; else {valid:
// false, reason: 'few' | 'close'}.
export function fitGcp(pairs) {
  const controls = pairs.filter((p) => !p.check && p.map);
  if (controls.length < 2) return { valid: false, reason: 'few' };
  // Centred on the means first: the surveyed coordinates may be hundreds of kilometres large.
  const mean = (list, f) => list.reduce((s, p) => s + f(p), 0) / list.length;
  const mx = mean(controls, (p) => p.map[0]), my = mean(controls, (p) => p.map[1]), mz = mean(controls, (p) => p.map[2]);
  const ge = mean(controls, (p) => p.e), gn = mean(controls, (p) => p.n), gz = mean(controls, (p) => p.z);
  let dot = 0, cross = 0, spreadMap = 0, spreadSurvey = 0;
  for (const p of controls) {
    const ax = p.map[0] - mx, ay = p.map[1] - my, bx = p.e - ge, by = p.n - gn;
    dot += ax * bx + ay * by;
    cross += ax * by - ay * bx;
    spreadMap += Math.hypot(ax, ay);
    spreadSurvey += Math.hypot(bx, by);
  }
  if (spreadMap / controls.length < 0.5) return { valid: false, reason: 'close' };
  const yaw = Math.atan2(cross, dot), c = Math.cos(yaw), s = Math.sin(yaw);
  const tx = ge - (c * mx - s * my), ty = gn - (s * mx + c * my), tz = gz - mz;
  const residuals = pairs.filter((p) => p.map).map((p) => {
    const de = c * p.map[0] - s * p.map[1] + tx - p.e, dn = s * p.map[0] + c * p.map[1] + ty - p.n, dz = p.map[2] + tz - p.z;
    return { name: p.name, check: !!p.check, de, dn, dz, horizontal: Math.hypot(de, dn) };
  });
  const rmse = (list) => (list.length ? {
    horizontal: Math.sqrt(list.reduce((s, r) => s + r.horizontal ** 2, 0) / list.length),
    vertical: Math.sqrt(list.reduce((s, r) => s + r.dz ** 2, 0) / list.length),
  } : null);
  return {
    valid: true, yaw, tx, ty, tz,
    // Surveyed distances against the map's, in parts per million (positive: the survey is larger).
    scalePpm: (spreadSurvey / spreadMap - 1) * 1e6,
    controls: controls.length, checks: residuals.filter((r) => r.check).length, residuals,
    control: rmse(residuals.filter((r) => !r.check)), check: rmse(residuals.filter((r) => r.check)),
  };
}

// The residual report as CSV: each point (surveyed coordinates, the map's after the fit, the
// differences), then the RMSE of the control and check points, the transform and the scale.
// `northFirst` writes X as the northing, as the points were given.
export function gcpCsv(pairs, fit, { northFirst = false, title = '' } = {}) {
  const f = (v, d = 3) => (Math.round(v * 10 ** d) / 10 ** d).toFixed(d);
  const xy = (e, n) => (northFirst ? [n, e] : [e, n]);
  const [hx, hy] = northFirst ? ['X (north)', 'Y (east)'] : ['X (east)', 'Y (north)'];
  const rows = [];
  if (title) rows.push(`# ${title}`);
  rows.push(['name', 'role', `survey ${hx}`, `survey ${hy}`, 'survey Z', `map ${hx}`, `map ${hy}`, 'map Z',
    `d${hx.split(' ')[0]}`, `d${hy.split(' ')[0]}`, 'dZ', 'horizontal', 'picked'].join(','));
  const byName = new Map((fit.residuals || []).map((r) => [r.name, r]));
  for (const p of pairs) {
    const r = byName.get(p.name);
    const role = p.check ? 'check' : 'control';
    const [sx, sy] = xy(p.e, p.n);
    if (!p.map || !r) { rows.push([p.name, role, f(sx), f(sy), f(p.z), '', '', '', '', '', '', '', 'no'].join(',')); continue; }
    const [mx, my] = xy(p.e + r.de, p.n + r.dn);
    const [dx, dy] = xy(r.de, r.dn);
    rows.push([p.name, role, f(sx), f(sy), f(p.z), f(mx), f(my), f(p.z + r.dz), f(dx), f(dy), f(r.dz), f(r.horizontal), 'yes'].join(','));
  }
  rows.push('');
  for (const [label, e] of [['control', fit.control], ['check', fit.check]]) {
    if (e) rows.push(`RMSE ${label} points (${label === 'control' ? fit.controls : fit.checks}),horizontal,${f(e.horizontal)},vertical,${f(e.vertical)}`);
  }
  rows.push(`turn (deg),${f((fit.yaw * 180) / Math.PI, 5)}`);
  rows.push(`move east north up (m),${f(fit.tx)},${f(fit.ty)},${f(fit.tz)}`);
  rows.push(`scale (ppm; not applied),${f(fit.scalePpm, 0)}`);
  return rows.join('\n') + '\n';
}
