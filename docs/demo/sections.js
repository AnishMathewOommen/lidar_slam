// Sections of the map: a horizontal slice (the points at a height above the local ground, as a
// floor plan of what stands there) and a vertical section along a path drawn on the map (the
// points near it, unfolded onto the distance along the path and the height). Each is thinned to
// one point per `cell` square and saved as SVG (to look at) or DXF (POINTs, for CAD). Pure
// JavaScript: web/sections_check.mjs runs it in Node.

const fmt = (v) => (Math.round(v * 1000) / 1000).toString();

// The points (xyz) between height - thickness / 2 and height + thickness / 2 above the ground
// (ground: z(x, y), e.g. site_plan.js groundModel), as a Float32Array xyz.
export function horizontalSlice(points, count, ground, { height = 1.2, thickness = 0.1 } = {}) {
  const lo = height - thickness / 2, hi = height + thickness / 2;
  const out = [];
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    const above = z - ground(x, y);
    if (above >= lo && above < hi) out.push(x, y, z);
  }
  return Float32Array.from(out);
}

// The points within width / 2 of the vertical plane through each leg of `path` ([[x, y], ...]) and
// between its ends: uv (distance along the path, z) and their xyz, both Float32Array. A point near
// two legs (at a bend) goes with the first. Also the length of each leg.
export function verticalSection(points, count, path, { width = 0.2 } = {}) {
  const legs = [];
  let along = 0;
  for (let k = 0; k + 1 < path.length; k++) {
    const [x0, y0] = path[k], [x1, y1] = path[k + 1];
    const length = Math.hypot(x1 - x0, y1 - y0);
    if (length < 1e-6) continue;
    legs.push({ x0, y0, ux: (x1 - x0) / length, uy: (y1 - y0) / length, length, start: along });
    along += length;
  }
  const uv = [], xyz = [];
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    for (const leg of legs) {
      const dx = x - leg.x0, dy = y - leg.y0;
      const s = dx * leg.ux + dy * leg.uy;
      if (s < 0 || s > leg.length || Math.abs(dx * leg.uy - dy * leg.ux) > width / 2) continue;
      uv.push(leg.start + s, z);
      xyz.push(x, y, z);
      break;
    }
  }
  return { uv: Float32Array.from(uv), xyz: Float32Array.from(xyz), legs: legs.map((l) => l.length) };
}

// One point (the centre) per `cell` square holding any of uv's points, in order of the squares
// (so the same points in any order give the same result).
export function thinCells(uv, cell) {
  const keys = new Set();
  for (let k = 0; k + 1 < uv.length; k += 2) {
    const i = Math.floor(uv[k] / cell), j = Math.floor(uv[k + 1] / cell);
    if (Number.isFinite(i) && Number.isFinite(j)) keys.add((i + 1048576) * 2097152 + (j + 1048576));
  }
  const sorted = Float64Array.from(keys).sort();
  const out = new Float32Array(sorted.length * 2);
  sorted.forEach((key, n) => {
    const i = Math.floor(key / 2097152) - 1048576, j = (key % 2097152) - 1048576;
    out[2 * n] = (i + 0.5) * cell;
    out[2 * n + 1] = (j + 0.5) * cell;
  });
  return out;
}

const escape = (s) => s.replace(/[<&>]/g, (c) => ({ '<': '&lt;', '&': '&amp;', '>': '&gt;' })[c]);

// An SVG of thinned points (thinCells), 1 user unit = 1 m, v up: each a `cell` square (larger on a
// large drawing).
// kind 'plan' (u, v = x, y: a scale bar) or 'elevation' (u, v = along, height: a scale bar and
// height lines with their heights). `marks` ([u, ...]) draws dashed vertical lines (the bends of
// the path of an elevation).
export function sectionSvg(cells, { cell, kind = 'plan', title = '', marks = [] } = {}) {
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (let k = 0; k < cells.length; k += 2) {
    minX = Math.min(minX, cells[k]); maxX = Math.max(maxX, cells[k]);
    minY = Math.min(minY, cells[k + 1]); maxY = Math.max(maxY, cells[k + 1]);
  }
  if (!Number.isFinite(minX)) { minX = minY = 0; maxX = maxY = 10; }
  const pad = 0.05 * Math.max(maxX - minX, maxY - minY) + 3;
  minX -= pad; minY -= pad; maxX += pad; maxY += pad;
  const w = maxX - minX, h = maxY - minY;
  const font = Math.max(0.6, w / 90), stroke = Math.max(0.05, w / 1000);
  const px = Math.round(Math.min(2400, Math.max(600, w * 20)));
  const parts = [`<svg xmlns="http://www.w3.org/2000/svg" viewBox="${fmt(minX)} ${fmt(-maxY)} ${fmt(w)} ${fmt(h)}" width="${px}" height="${Math.round(px * h / w)}">`,
    `<rect x="${fmt(minX)}" y="${fmt(-maxY)}" width="${fmt(w)}" height="${fmt(h)}" fill="#fff"/>`];
  if (kind === 'elevation') {
    // Height lines every 1, 2, 5 or 10 m.
    const step = [1, 2, 5, 10, 20, 50].find((s) => (maxY - minY) / s <= 12) || 100;
    parts.push(`<g stroke="#cbd5e1" stroke-width="${fmt(stroke)}" font-family="sans-serif" font-size="${fmt(font)}" fill="#64748b">`);
    for (let v = Math.ceil(minY / step) * step; v <= maxY; v += step) {
      parts.push(`<line x1="${fmt(minX)}" y1="${fmt(-v)}" x2="${fmt(maxX)}" y2="${fmt(-v)}"/>`);
      parts.push(`<text x="${fmt(minX + font / 2)}" y="${fmt(-v - font / 4)}" stroke="none">${fmt(v)} m</text>`);
    }
    parts.push('</g>');
    if (marks.length) {
      parts.push(`<g stroke="#3b82f6" stroke-width="${fmt(stroke * 2)}" stroke-dasharray="${fmt(4 * stroke * 2)} ${fmt(3 * stroke * 2)}">`);
      for (const u of marks) parts.push(`<line x1="${fmt(u)}" y1="${fmt(-maxY)}" x2="${fmt(u)}" y2="${fmt(-minY)}"/>`);
      parts.push('</g>');
    }
  }
  // Each square drawn at least 1/800 of the drawing wide, so that a large map still shows.
  const dot = Math.max(cell, w / 800), d = [];
  for (let k = 0; k < cells.length; k += 2) {
    d.push(`M${fmt(cells[k] - dot / 2)} ${fmt(-cells[k + 1] - dot / 2)}h${fmt(dot)}v${fmt(dot)}h${fmt(-dot)}z`);
  }
  parts.push(`<path fill="#111" d="${d.join('')}"/>`);
  const bar = [1, 2, 5].flatMap((m) => [1, 10, 100, 1000].map((p) => m * p)).filter((v) => v <= w / 5).sort((a, b) => b - a)[0] || 1;
  const bx = minX + pad / 2, by = -minY - pad / 3;
  parts.push(`<g stroke="#111" stroke-width="${fmt(stroke * 2)}"><line x1="${fmt(bx)}" y1="${fmt(by)}" x2="${fmt(bx + bar)}" y2="${fmt(by)}"/>` +
    `<line x1="${fmt(bx)}" y1="${fmt(by - font / 2)}" x2="${fmt(bx)}" y2="${fmt(by)}"/><line x1="${fmt(bx + bar)}" y1="${fmt(by - font / 2)}" x2="${fmt(bx + bar)}" y2="${fmt(by)}"/></g>`);
  parts.push(`<text x="${fmt(bx + bar / 2)}" y="${fmt(by - 0.4 * font)}" font-family="sans-serif" font-size="${fmt(font)}" text-anchor="middle">${bar} m</text>`);
  if (title) parts.push(`<text x="${fmt(minX + pad / 2)}" y="${fmt(-maxY + 1.5 * font)}" font-family="sans-serif" font-size="${fmt(1.2 * font)}">${escape(title)}</text>`);
  parts.push('</svg>');
  return parts.join('\n');
}

// The same points as a DXF (R12, metres): a POINT each on layer SECTION, at (u, v) for a plan (z
// the slice height) and at (u, 0, v) for an elevation (so the section stands upright in CAD).
export function sectionDxf(cells, { kind = 'plan', z = 0 } = {}) {
  const out = ['0', 'SECTION', '2', 'HEADER', '9', '$INSUNITS', '70', '6', '0', 'ENDSEC', '0', 'SECTION', '2', 'ENTITIES'];
  for (let k = 0; k < cells.length; k += 2) {
    const [x, y, h] = kind === 'elevation' ? [cells[k], 0, cells[k + 1]] : [cells[k], cells[k + 1], z];
    out.push('0', 'POINT', '8', 'SECTION', '10', fmt(x), '20', fmt(y), '30', fmt(h));
  }
  out.push('0', 'ENDSEC', '0', 'EOF');
  return out.join('\n') + '\n';
}
