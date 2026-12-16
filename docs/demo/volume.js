// The volume inside a polygon drawn on the map (a stockpile, a pit, an excavation), between the
// map's top surface and a base. The surface is a grid of `cell` squares inside the polygon (seen
// from above): each square takes the mean height of its points within `topBand` of its highest
// one (the top surface, unbiased on a slope), squares without points are filled from their
// neighbours. The base is a plane fitted to the surface along the polygon's edge (the ground
// around a pile), a level plane at the edge's lowest height, or a level plane at a given height.
// Volume above the base is fill, below it cut. Pure JavaScript: web/volume_check.mjs runs it in
// Node.

export const VOLUME_DEFAULTS = {
  cell: 0.25,      // m
  topBand: 0.2,    // m, a square's surface is the mean of its points this close to its highest
  fillSteps: 20,   // squares, how far holes are filled
  maxCells: 4e6,   // the cell grows past this many squares
};

const fmt = (v, d = 3) => (Math.round(v * 10 ** d) / 10 ** d).toString();

// Whether (x, y) is inside the polygon ([[x, y], ...], closed implicitly).
export function insidePolygon(polygon, x, y) {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const [xi, yi] = polygon[i], [xj, yj] = polygon[j];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

// The area of the polygon seen from above (m²).
export function polygonArea(polygon) {
  let a = 0;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) a += polygon[j][0] * polygon[i][1] - polygon[i][0] * polygon[j][1];
  return Math.abs(a) / 2;
}

// The top surface inside the polygon: {minX, minY, cell, width, height, inside: Uint8Array,
// z: Float32Array (NaN where unknown), edge: Uint8Array (inside squares on the polygon's edge)}.
// With `placed` ({yaw, tx, ty, tz (optional)}), the points are moved by it first: the polygon and
// the grid are in that frame (the georeferenced one the page saves in).
export function surfaceGrid(points, count, polygon, options = {}) {
  const o = { ...VOLUME_DEFAULTS, ...options };
  const pc = o.placed ? Math.cos(o.placed.yaw) : 1, ps = o.placed ? Math.sin(o.placed.yaw) : 0;
  const ptx = o.placed ? o.placed.tx : 0, pty = o.placed ? o.placed.ty : 0, ptz = (o.placed && o.placed.tz) || 0;
  if (!polygon || polygon.length < 3) return null;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const [x, y] of polygon) { minX = Math.min(minX, x); minY = Math.min(minY, y); maxX = Math.max(maxX, x); maxY = Math.max(maxY, y); }
  let cell = o.cell;
  while (((maxX - minX) / cell + 1) * ((maxY - minY) / cell + 1) > o.maxCells) cell *= 2;
  const W = Math.max(1, Math.ceil((maxX - minX) / cell)), H = Math.max(1, Math.ceil((maxY - minY) / cell));
  const inside = new Uint8Array(W * H);
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
    inside[j * W + i] = insidePolygon(polygon, minX + (i + 0.5) * cell, minY + (j + 0.5) * cell) ? 1 : 0;
  }
  const square = (k) => {
    const u = points[3 * k], w = points[3 * k + 1], x = pc * u - ps * w + ptx, y = ps * u + pc * w + pty;
    if (!(x >= minX && x < maxX && y >= minY && y < maxY)) return -1;
    const s = Math.min(H - 1, Math.floor((y - minY) / cell)) * W + Math.min(W - 1, Math.floor((x - minX) / cell));
    return inside[s] ? s : -1;
  };
  const top = new Float32Array(W * H).fill(-Infinity);
  for (let k = 0; k < count; k++) {
    const s = square(k), z = points[3 * k + 2] + ptz;
    if (s >= 0 && Number.isFinite(z) && z > top[s]) top[s] = z;
  }
  const sum = new Float64Array(W * H), n = new Uint32Array(W * H);
  for (let k = 0; k < count; k++) {
    const s = square(k), z = points[3 * k + 2] + ptz;
    if (s >= 0 && z >= top[s] - o.topBand) { sum[s] += z; n[s]++; }
  }
  let z = new Float32Array(W * H).fill(NaN);
  for (let s = 0; s < W * H; s++) if (n[s]) z[s] = sum[s] / n[s];
  // Holes inside the polygon: the mean of the known neighbours (two at least), step by step.
  for (let step = 0; step < o.fillSteps; step++) {
    const next = z.slice();
    let filled = 0;
    for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
      const s = j * W + i;
      if (!inside[s] || !Number.isNaN(z[s])) continue;
      let a = 0, m = 0;
      for (let dj = -1; dj <= 1; dj++) for (let di = -1; di <= 1; di++) {
        const ii = i + di, jj = j + dj;
        if ((di || dj) && ii >= 0 && jj >= 0 && ii < W && jj < H && !Number.isNaN(z[jj * W + ii])) { a += z[jj * W + ii]; m++; }
      }
      if (m >= 2) { next[s] = a / m; filled++; }
    }
    z = next;
    if (!filled) break;
  }
  const edge = new Uint8Array(W * H);
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
    const s = j * W + i;
    if (!inside[s]) continue;
    edge[s] = i === 0 || j === 0 || i === W - 1 || j === H - 1 || !inside[s - 1] || !inside[s + 1] || !inside[s - W] || !inside[s + W] ? 1 : 0;
  }
  return { minX, minY, cell, width: W, height: H, inside, z, edge };
}

// The base under the surface: {kind, a, b, c} for z = a + b x + c y.
//   'edge': the least-squares plane through the edge squares (level when they cannot tilt it);
//   'lowest': level at the edge's lowest height (its 2nd percentile);
//   'height': level at `height`.
export function basePlane(grid, kind = 'edge', height = 0) {
  if (kind === 'height') return { kind, a: height, b: 0, c: 0 };
  const xs = [], ys = [], zs = [];
  for (let j = 0; j < grid.height; j++) for (let i = 0; i < grid.width; i++) {
    const s = j * grid.width + i;
    if (grid.edge[s] && !Number.isNaN(grid.z[s])) {
      xs.push(grid.minX + (i + 0.5) * grid.cell); ys.push(grid.minY + (j + 0.5) * grid.cell); zs.push(grid.z[s]);
    }
  }
  if (!zs.length) return null;
  if (kind === 'lowest') {
    const sorted = zs.slice().sort((p, q) => p - q);
    return { kind, a: sorted[Math.floor(0.02 * (sorted.length - 1))], b: 0, c: 0 };
  }
  // Centred least squares: z - mz = b (x - mx) + c (y - my).
  const n = zs.length, mean = (v) => v.reduce((s, x) => s + x, 0) / n;
  const mx = mean(xs), my = mean(ys), mz = mean(zs);
  let sxx = 0, sxy = 0, syy = 0, sxz = 0, syz = 0;
  for (let k = 0; k < n; k++) {
    const dx = xs[k] - mx, dy = ys[k] - my, dz = zs[k] - mz;
    sxx += dx * dx; sxy += dx * dy; syy += dy * dy; sxz += dx * dz; syz += dy * dz;
  }
  const det = sxx * syy - sxy * sxy;
  if (n < 3 || det < 1e-9 * (sxx + syy) ** 2) return { kind, a: mz, b: 0, c: 0 };
  const b = (sxz * syy - syz * sxy) / det, c = (syz * sxx - sxz * sxy) / det;
  return { kind, a: mz - b * mx - c * my, b, c };
}

// The volume between the surface and the base: {fill, cut, net (m³), area (m², inside squares),
// known (share of them with a height), maxUp, maxDown (m), thickness: Float32Array (NaN outside or
// unknown)}.
export function volumeBetween(grid, base) {
  const { width: W, height: H, cell } = grid;
  const thickness = new Float32Array(W * H).fill(NaN);
  let fill = 0, cut = 0, inside = 0, known = 0, maxUp = 0, maxDown = 0;
  for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) {
    const s = j * W + i;
    if (!grid.inside[s]) continue;
    inside++;
    if (Number.isNaN(grid.z[s])) continue;
    known++;
    const d = grid.z[s] - (base.a + base.b * (grid.minX + (i + 0.5) * cell) + base.c * (grid.minY + (j + 0.5) * cell));
    thickness[s] = d;
    if (d > 0) { fill += d; maxUp = Math.max(maxUp, d); } else { cut -= d; maxDown = Math.max(maxDown, -d); }
  }
  const a = cell * cell;
  return { fill: fill * a, cut: cut * a, net: (fill - cut) * a, area: inside * a, known: inside ? known / inside : 0, maxUp, maxDown, thickness };
}

// The whole measurement: {grid, base, ...volumeBetween}, or null without a polygon or points in it.
export function measureVolume(points, count, polygon, { base = 'edge', height = 0, ...options } = {}) {
  const grid = surfaceGrid(points, count, polygon, options);
  if (!grid) return null;
  const plane = basePlane(grid, base, height);
  if (!plane) return null;
  return { grid, base: plane, ...volumeBetween(grid, plane) };
}

// A short report as CSV (key, value, unit).
export function volumeCsv(v, polygon, { title = '', frame = 'map' } = {}) {
  const rows = [['item', 'value', 'unit']];
  if (title) rows.push(['title', title, '']);
  rows.push(['frame', frame, '']);
  rows.push(['fill (above the base)', fmt(v.fill, 2), 'm3'], ['cut (below the base)', fmt(v.cut, 2), 'm3'],
    ['net (fill - cut)', fmt(v.net, 2), 'm3'], ['area', fmt(v.area, 2), 'm2'],
    ['surface known', fmt(100 * v.known, 1), '%'], ['highest above the base', fmt(v.maxUp, 3), 'm'],
    ['deepest below the base', fmt(v.maxDown, 3), 'm'], ['grid cell', fmt(v.grid.cell, 3), 'm'],
    ['base', v.base.kind, ''], ['base z = a + b x + c y: a', fmt(v.base.a, 4), 'm'],
    ['base b', fmt(v.base.b, 6), ''], ['base c', fmt(v.base.c, 6), '']);
  polygon.forEach(([x, y], k) => rows.push([`polygon ${k + 1} x`, fmt(x), 'm'], [`polygon ${k + 1} y`, fmt(y), 'm']));
  return rows.map((r) => r.map((c) => (/[",]/.test(c) ? `"${String(c).replace(/"/g, '""')}"` : c)).join(',')).join('\n') + '\n';
}

// The colour scale's half-range (m): the 98th percentile of |thickness|, so a building or a tree
// inside the area does not wash out the rest.
export function thicknessRange(thickness) {
  const a = Float32Array.from(thickness.filter((d) => !Number.isNaN(d)), Math.abs).sort();
  return a.length ? Math.max(0.05, a[Math.floor(0.98 * (a.length - 1))]) : 1;
}

// The colour of a thickness (m) on a scale of ±`range`: red above the base, blue below.
export function thicknessColor(d, range) {
  const u = Math.max(-1, Math.min(1, d / (range || 1)));
  const w = [247, 247, 247], hot = [185, 28, 28], cold = [29, 78, 216];
  const to = u >= 0 ? hot : cold, k = Math.abs(u);
  return w.map((c, i) => Math.round(c + (to[i] - c) * k));
}

// The thickness as SVG (1 unit = 1 m, y up): coloured squares, the polygon, a legend, the totals.
export function volumeSvg(v, polygon, { title = '' } = {}) {
  const { grid } = v;
  const pad = 0.05 * Math.max(grid.width, grid.height) * grid.cell + 1;
  const minX = grid.minX - pad, minY = grid.minY - pad;
  const maxX = grid.minX + grid.width * grid.cell + pad, maxY = grid.minY + grid.height * grid.cell + pad + 0.12 * (grid.height * grid.cell + 2 * pad);
  const w = maxX - minX, h = maxY - minY, font = Math.max(0.2, w / 45);
  const px = Math.round(Math.min(2000, Math.max(800, w * 40)));
  const range = thicknessRange(v.thickness);
  const parts = [`<svg xmlns="http://www.w3.org/2000/svg" viewBox="${fmt(minX)} ${fmt(-maxY)} ${fmt(w)} ${fmt(h)}" width="${px}" height="${Math.round(px * h / w)}">`,
    `<rect x="${fmt(minX)}" y="${fmt(-maxY)}" width="${fmt(w)}" height="${fmt(h)}" fill="#fff"/>`];
  // One path per colour (40 steps each way): far fewer elements than squares.
  const byColour = new Map();
  for (let j = 0; j < grid.height; j++) for (let i = 0; i < grid.width; i++) {
    const d = v.thickness[j * grid.width + i];
    if (Number.isNaN(d)) continue;
    const q = Math.round(Math.max(-1, Math.min(1, d / range)) * 40);
    const x = grid.minX + i * grid.cell, y = grid.minY + (j + 1) * grid.cell;
    if (!byColour.has(q)) byColour.set(q, []);
    byColour.get(q).push(`M${fmt(x)} ${fmt(-y)}h${fmt(grid.cell)}v${fmt(grid.cell)}h${fmt(-grid.cell)}z`);
  }
  for (const [q, d] of byColour) parts.push(`<path fill="rgb(${thicknessColor((q / 40) * range, range).join(',')})" d="${d.join('')}"/>`);
  parts.push(`<polygon fill="none" stroke="#111" stroke-width="${fmt(w / 600)}" points="${polygon.map(([x, y]) => `${fmt(x)},${fmt(-y)}`).join(' ')}"/>`);
  const lx = minX + pad / 2, ly = -maxY + 1.4 * font;
  const caption = `${title}${title ? ' — ' : ''}fill ${fmt(v.fill, 2)} m³, cut ${fmt(v.cut, 2)} m³, net ${fmt(v.net, 2)} m³ over ${fmt(v.area, 1)} m²`;
  parts.push(`<text x="${fmt(lx)}" y="${fmt(ly)}" font-family="sans-serif" font-size="${fmt(font)}">${caption.replace(/[<&>]/g, (ch) => ({ '<': '&lt;', '&': '&amp;', '>': '&gt;' })[ch])}</text>`);
  const bw = w / 3, bh = font * 0.8, by = ly + 0.8 * font;
  for (let k = 0; k < 40; k++) {
    const d = (-1 + (2 * k + 1) / 40) * range;
    parts.push(`<rect x="${fmt(lx + (k * bw) / 40)}" y="${fmt(by)}" width="${fmt(bw / 40 + 0.001)}" height="${fmt(bh)}" fill="rgb(${thicknessColor(d, range).join(',')})"/>`);
  }
  parts.push(`<g font-family="sans-serif" font-size="${fmt(0.8 * font)}"><text x="${fmt(lx)}" y="${fmt(by + bh + font)}">−${fmt(range, 2)} m</text>` +
    `<text x="${fmt(lx + bw / 2)}" y="${fmt(by + bh + font)}" text-anchor="middle">0 (base)</text>` +
    `<text x="${fmt(lx + bw)}" y="${fmt(by + bh + font)}" text-anchor="end">+${fmt(range, 2)} m</text></g>`);
  parts.push('</svg>');
  return parts.join('\n');
}
