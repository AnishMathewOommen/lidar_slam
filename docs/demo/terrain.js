// The bare ground of the map: a terrain model (DTM) on a regular grid and its contour lines.
// Ground points are those within `groundBand` of the local ground (site_plan.js groundModel:
// the low points of each 2 m square, roofs and canopies left out); each `cell` square of the grid
// takes their mean height, squares without any are filled from their neighbours (up to
// `fillSteps` squares away) and the grid is smoothed once. Contours come from marching squares,
// joined into polylines. Saved as an ESRI ASCII grid (.asc, for GIS), DXF (3-D polylines) and SVG
// (contours over a hillshade). Pure JavaScript: web/terrain_check.mjs runs it in Node.

export const TERRAIN_DEFAULTS = {
  cell: 0.5,         // m
  groundBand: 0.3,   // m, points this close to the local ground are ground
  fillSteps: 10,     // squares, how far holes are filled
  maxCells: 4e6,     // the cell grows past this many squares
};

const fmt = (v) => (Math.round(v * 1000) / 1000).toString();

// The DTM of points (xyz) with ground z(x, y), in the frame moved by `placed` ({yaw, tx, ty, tz},
// optional): {minX, minY, cell, width, height, z: Float32Array (row 0 at minY; NaN where unknown)}.
export function terrainGrid(points, count, ground, options = {}) {
  const o = { ...TERRAIN_DEFAULTS, ...options };
  const c = o.placed ? Math.cos(o.placed.yaw) : 1, s = o.placed ? Math.sin(o.placed.yaw) : 0;
  const tx = o.placed ? o.placed.tx : 0, ty = o.placed ? o.placed.ty : 0, tz = (o.placed && o.placed.tz) || 0;
  const ground3 = [];
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!(Math.abs(z - ground(x, y)) <= o.groundBand)) continue;
    const u = c * x - s * y + tx, v = s * x + c * y + ty;
    ground3.push(u, v, z + tz);
    if (u < minX) minX = u; if (u > maxX) maxX = u; if (v < minY) minY = v; if (v > maxY) maxY = v;
  }
  if (!ground3.length) return null;
  let cell = o.cell;
  while (((maxX - minX) / cell + 1) * ((maxY - minY) / cell + 1) > o.maxCells) cell *= 2;
  minX = Math.floor(minX / cell) * cell; minY = Math.floor(minY / cell) * cell;
  const width = Math.floor((maxX - minX) / cell) + 1, height = Math.floor((maxY - minY) / cell) + 1;
  const sum = new Float64Array(width * height), n = new Uint32Array(width * height);
  for (let k = 0; k < ground3.length; k += 3) {
    const i = Math.min(width - 1, Math.floor((ground3[k] - minX) / cell));
    const j = Math.min(height - 1, Math.floor((ground3[k + 1] - minY) / cell));
    sum[j * width + i] += ground3[k + 2];
    n[j * width + i]++;
  }
  let z = new Float32Array(width * height);
  for (let q = 0; q < z.length; q++) z[q] = n[q] ? sum[q] / n[q] : NaN;
  // Holes: each step, an unknown square next to known ones takes their mean.
  for (let step = 0; step < o.fillSteps; step++) {
    const next = z.slice();
    let filled = 0;
    for (let j = 0; j < height; j++) for (let i = 0; i < width; i++) {
      if (!Number.isNaN(z[j * width + i])) continue;
      let t = 0, m = 0;
      for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        const a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= width || b >= height) continue;
        const v = z[b * width + a];
        if (!Number.isNaN(v)) { t += v; m++; }
      }
      if (m >= 2) { next[j * width + i] = t / m; filled++; }
    }
    z = next;
    if (!filled) break;
  }
  // Smoothed once (3 x 3 mean of the known squares).
  const smooth = new Float32Array(width * height);
  for (let j = 0; j < height; j++) for (let i = 0; i < width; i++) {
    if (Number.isNaN(z[j * width + i])) { smooth[j * width + i] = NaN; continue; }
    let t = 0, m = 0;
    for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
      const a = i + di, b = j + dj;
      if (a < 0 || b < 0 || a >= width || b >= height) continue;
      const v = z[b * width + a];
      if (!Number.isNaN(v)) { t += v; m++; }
    }
    smooth[j * width + i] = t / m;
  }
  return { minX, minY, cell, width, height, z: smooth };
}

// A contour interval for the grid's relief: about `lines` contours from the lowest to the highest.
export function contourInterval(grid, lines = 30) {
  // The relief between the 1st and 99th percentiles: a few odd squares do not coarsen it.
  const known = Float32Array.from(grid.z.filter((v) => !Number.isNaN(v))).sort();
  if (!known.length) return 1;
  const relief = known[Math.floor(0.99 * (known.length - 1))] - known[Math.floor(0.01 * (known.length - 1))];
  return [0.1, 0.2, 0.25, 0.5, 1, 2, 2.5, 5, 10, 20, 50].find((s) => relief / s <= lines) || 100;
}

// Contours of the grid every `interval` (squares centred on the grid points): [{level, index,
// points: [x, y, x, y, ...]}], index true every `indexEvery`-th level (an index contour).
export function contours(grid, interval, { indexEvery = 5 } = {}) {
  const { width: W, height: H, z, minX, minY, cell } = grid;
  let lo = Infinity, hi = -Infinity;
  for (const v of z) if (!Number.isNaN(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  const out = [];
  if (!Number.isFinite(lo)) return out;
  const px = (i) => minX + (i + 0.5) * cell, py = (j) => minY + (j + 0.5) * cell;
  for (let k = Math.ceil(lo / interval); k * interval <= hi; k++) {
    // A level exactly on a grid value would make a crossing at a corner: nudge it.
    const level = k * interval + 1e-6;
    // Each crossing on a grid edge (id: 2 * point + 0 along x, + 1 along y) and the segments
    // between the crossings of each square.
    const at = new Map();
    const cross = (id, i0, j0, i1, j1) => {
      if (at.has(id)) return id;
      const a = z[j0 * W + i0], b = z[j1 * W + i1], t = (level - a) / (b - a);
      at.set(id, [px(i0) + (px(i1) - px(i0)) * t, py(j0) + (py(j1) - py(j0)) * t]);
      return id;
    };
    const links = new Map();
    const link = (a, b) => {
      if (!links.has(a)) links.set(a, []);
      if (!links.has(b)) links.set(b, []);
      links.get(a).push(b);
      links.get(b).push(a);
    };
    for (let j = 0; j + 1 < H; j++) for (let i = 0; i + 1 < W; i++) {
      const v00 = z[j * W + i], v10 = z[j * W + i + 1], v01 = z[(j + 1) * W + i], v11 = z[(j + 1) * W + i + 1];
      if (Number.isNaN(v00 + v10 + v01 + v11)) continue;
      const code = (v00 > level) | ((v10 > level) << 1) | ((v11 > level) << 2) | ((v01 > level) << 3);
      if (code === 0 || code === 15) continue;
      const bottom = () => cross(2 * (j * W + i), i, j, i + 1, j);
      const top = () => cross(2 * ((j + 1) * W + i), i, j + 1, i + 1, j + 1);
      const left = () => cross(2 * (j * W + i) + 1, i, j, i, j + 1);
      const right = () => cross(2 * (j * W + i + 1) + 1, i + 1, j, i + 1, j + 1);
      const centre = (v00 + v10 + v01 + v11) / 4 > level;
      switch (code) {
        case 1: case 14: link(left(), bottom()); break;
        case 2: case 13: link(bottom(), right()); break;
        case 3: case 12: link(left(), right()); break;
        case 4: case 11: link(right(), top()); break;
        case 6: case 9: link(bottom(), top()); break;
        case 7: case 8: link(left(), top()); break;
        case 5: if (centre) { link(left(), top()); link(bottom(), right()); } else { link(left(), bottom()); link(right(), top()); } break;
        case 10: if (centre) { link(left(), bottom()); link(right(), top()); } else { link(left(), top()); link(bottom(), right()); } break;
        default: break;
      }
    }
    // Chains: from each end (a crossing with one link) first, then the closed loops.
    const used = new Set();
    const walk = (startId) => {
      const pts = [];
      let prev = -1, id = startId;
      for (;;) {
        used.add(id);
        pts.push(...at.get(id));
        const next = links.get(id).find((n) => n !== prev && !used.has(n));
        if (next === undefined) {
          // A closed loop: back to the start.
          if (links.get(id).includes(startId) && pts.length > 4 && prev !== startId) pts.push(...at.get(startId));
          break;
        }
        prev = id;
        id = next;
      }
      return pts;
    };
    const ids = [...links.keys()].sort((a, b) => a - b);
    for (const id of ids) if (!used.has(id) && links.get(id).length === 1) out.push({ level: k * interval, index: k % indexEvery === 0, points: walk(id) });
    for (const id of ids) if (!used.has(id)) out.push({ level: k * interval, index: k % indexEvery === 0, points: walk(id) });
  }
  return out;
}

// The grid as an ESRI ASCII grid (cell centres from xllcenter / yllcenter, NODATA -9999).
export function terrainAsc(grid) {
  const { width, height, z, minX, minY, cell } = grid;
  const lines = [`ncols ${width}`, `nrows ${height}`, `xllcenter ${fmt(minX + cell / 2)}`, `yllcenter ${fmt(minY + cell / 2)}`,
    `cellsize ${fmt(cell)}`, 'NODATA_value -9999'];
  for (let j = height - 1; j >= 0; j--) {
    const row = [];
    for (let i = 0; i < width; i++) {
      const v = z[j * width + i];
      row.push(Number.isNaN(v) ? '-9999' : v.toFixed(3));
    }
    lines.push(row.join(' '));
  }
  return lines.join('\n') + '\n';
}

// The contours as DXF (R12, metres): a 3-D POLYLINE each at its height, on layer CONTOUR (or
// CONTOUR_INDEX for index contours).
export function contoursDxf(lines) {
  const out = ['0', 'SECTION', '2', 'HEADER', '9', '$INSUNITS', '70', '6', '0', 'ENDSEC', '0', 'SECTION', '2', 'ENTITIES'];
  for (const l of lines) {
    const layer = l.index ? 'CONTOUR_INDEX' : 'CONTOUR';
    out.push('0', 'POLYLINE', '8', layer, '66', '1', '70', '8', '10', '0', '20', '0', '30', fmt(l.level));
    for (let k = 0; k < l.points.length; k += 2) {
      out.push('0', 'VERTEX', '8', layer, '10', fmt(l.points[k]), '20', fmt(l.points[k + 1]), '30', fmt(l.level), '70', '32');
    }
    out.push('0', 'SEQEND', '8', layer);
  }
  out.push('0', 'ENDSEC', '0', 'EOF');
  return out.join('\n') + '\n';
}

// A hillshade of the grid (light from the north-west, 45 degrees up) as RGBA, row 0 at the top
// (maxY), unknown squares white.
export function hillshade(grid) {
  const { width: W, height: H, z, cell } = grid;
  const data = new Uint8ClampedArray(W * H * 4);
  const az = (315 * Math.PI) / 180, alt = Math.PI / 4;
  const at = (i, j) => z[Math.min(H - 1, Math.max(0, j)) * W + Math.min(W - 1, Math.max(0, i))];
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
    const o = ((H - 1 - j) * W + i) * 4;
    const v = z[j * W + i];
    let shade = 255;
    if (!Number.isNaN(v)) {
      const dx = (at(i + 1, j) - at(i - 1, j)) / (2 * cell), dy = (at(i, j + 1) - at(i, j - 1)) / (2 * cell);
      const gx = Number.isNaN(dx) ? 0 : dx, gy = Number.isNaN(dy) ? 0 : dy;
      const slope = Math.atan(Math.hypot(gx, gy)), aspect = Math.atan2(gy, -gx);
      const lit = Math.cos(Math.PI / 2 - alt) * Math.cos(slope) + Math.sin(Math.PI / 2 - alt) * Math.sin(slope) * Math.cos(az - aspect);
      shade = Math.round(150 + 105 * Math.max(0, lit));
    }
    data[o] = data[o + 1] = data[o + 2] = shade;
    data[o + 3] = 255;
  }
  return { width: W, height: H, data };
}

// The contours as SVG (1 unit = 1 m, y up) over an optional background image ({href}, the
// hillshade, covering the grid), index contours thicker and labelled with their height.
export function contoursSvg(grid, lines, { interval, title = '', background = null } = {}) {
  const pad = 0.03 * Math.max(grid.width, grid.height) * grid.cell + 3;
  const minX = grid.minX - pad, minY = grid.minY - pad;
  const maxX = grid.minX + grid.width * grid.cell + pad, maxY = grid.minY + grid.height * grid.cell + pad;
  const w = maxX - minX, h = maxY - minY;
  const stroke = Math.max(0.05, w / 1500), font = Math.max(0.8, w / 110);
  const px = Math.round(Math.min(2400, Math.max(800, w * 8)));
  const parts = [`<svg xmlns="http://www.w3.org/2000/svg" viewBox="${fmt(minX)} ${fmt(-maxY)} ${fmt(w)} ${fmt(h)}" width="${px}" height="${Math.round(px * h / w)}">`,
    `<rect x="${fmt(minX)}" y="${fmt(-maxY)}" width="${fmt(w)}" height="${fmt(h)}" fill="#fff"/>`];
  if (background) {
    parts.push(`<image href="${background.href}" x="${fmt(grid.minX)}" y="${fmt(-(grid.minY + grid.height * grid.cell))}" ` +
      `width="${fmt(grid.width * grid.cell)}" height="${fmt(grid.height * grid.cell)}" preserveAspectRatio="none" opacity="0.8"/>`);
  }
  const path = (l) => {
    const d = [];
    for (let k = 0; k < l.points.length; k += 2) d.push(`${k ? 'L' : 'M'}${fmt(l.points[k])} ${fmt(-l.points[k + 1])}`);
    return d.join('');
  };
  parts.push(`<path fill="none" stroke="#a16207" stroke-width="${fmt(stroke)}" d="${lines.filter((l) => !l.index).map(path).join('')}"/>`);
  parts.push(`<path fill="none" stroke="#713f12" stroke-width="${fmt(stroke * 2.5)}" d="${lines.filter((l) => l.index).map(path).join('')}"/>`);
  parts.push(`<g font-family="sans-serif" font-size="${fmt(font)}" fill="#713f12" text-anchor="middle">`);
  for (const l of lines) {
    if (!l.index || l.points.length < 8) continue;
    const m = 2 * Math.floor(l.points.length / 4);
    parts.push(`<text x="${fmt(l.points[m])}" y="${fmt(-l.points[m + 1])}" dy="${fmt(-0.3 * font)}" paint-order="stroke" stroke="#fff" stroke-width="${fmt(font / 4)}">${fmt(l.level)}</text>`);
  }
  parts.push('</g>');
  const bar = [1, 2, 5].flatMap((m) => [1, 10, 100, 1000].map((p) => m * p)).filter((v) => v <= w / 5).sort((a, b) => b - a)[0] || 1;
  const bx = minX + pad / 2, by = -minY - pad / 3;
  parts.push(`<g stroke="#111" stroke-width="${fmt(stroke * 2)}"><line x1="${fmt(bx)}" y1="${fmt(by)}" x2="${fmt(bx + bar)}" y2="${fmt(by)}"/></g>`);
  parts.push(`<text x="${fmt(bx + bar / 2)}" y="${fmt(by - 0.4 * font)}" font-family="sans-serif" font-size="${fmt(font)}" text-anchor="middle">${bar} m</text>`);
  const caption = `${title}${title ? ' — ' : ''}contours every ${fmt(interval)} m`;
  parts.push(`<text x="${fmt(minX + pad / 2)}" y="${fmt(-maxY + 1.5 * font)}" font-family="sans-serif" font-size="${fmt(1.1 * font)}">${caption.replace(/[<&>]/g, (ch) => ({ '<': '&lt;', '&': '&amp;', '>': '&gt;' })[ch])}</text>`);
  parts.push('</svg>');
  return parts.join('\n');
}
