// Doors and windows: the openings in a storey's walls.
//
// Each wall is looked at face on: the storey's points within `reach` of its plane (either side) on
// a grid of `cell` squares along it and up from the floor. An opening is a hole in what that grid
// sees: a part of it with no point, nearly rectangular (`fill`), inside the wall (not at its ends)
// and under its top. One standing on the floor, `doorWidth` wide and at least `doorHeight` high, is
// a door; one with a sill (at least `sill` up), at least `windowSize` wide and high, a window.
// Looking `reach` either side keeps a part of a wall hidden behind a cupboard from being taken for
// an opening (the cupboard is there), while a doorway or a window leaves the space empty. A window
// whose glass was seen is no hole; in an outer wall it is found by what was seen through it. A thick
// wall may be found as two (its faces): an opening in both is kept once.
//
// BSD-2-Clause, part of the lidarslam browser demo.

export const OPENING_DEFAULTS = {
  cell: 0.1, reach: 0.2, fill: 0.75, doorWidth: [0.6, 2.5], doorHeight: 1.8, sill: 0.3, windowSize: 0.6, maxWindow: 4, top: 3.5, same: 0.4, faces: 0.6,
  inLine: 0.15, gap: [0.4, 4], into: 0.3, through: [0.3, 1.0], throughFill: 0.6, throughGrow: 2, floorCells: null, floorCell: 0.5,
};

// points: the storey's xyz; segments: its walls (x0, y0, x1, y1); z: its floor's height; ceiling:
// its ceiling's (or not finite). [{kind: 'door' | 'window', wall (its index; -1: between two walls in
// line), s0, s1 (m along it), bottom, top (heights), x0, y0, x1, y1 (its ends on the plan), width, height}]
export function findOpenings(points, segments, z, ceiling, options = {}) {
  const o = { ...OPENING_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  // Up to the ceiling's row (seen, it closes a door's hole at the top), or `top`.
  const top = Math.min(o.top, Number.isFinite(ceiling) ? ceiling - z + o.cell : o.top);
  const H = Math.floor(top / o.cell);
  // The rows looked in: above the floor's, under the ceiling's (a hole may reach it: a door without
  // a lintel, a window high in a basement); with no ceiling, under the top, which a hole must not reach.
  const last = Number.isFinite(ceiling) ? H - 2 : H - 1;
  const first = 1;  // the row at the floor (its points) is left out; a door's hole starts above it
  const openings = [];
  if (H < 4) return openings;
  // The holes in the wall from (ax, ay) along (ux, uy) for L m: {c0, c1, r0, r1 (cells), kind}.
  const holes = (ax, ay, ux, uy, L) => {
    const W = Math.ceil(L / o.cell), found = [];
    const seen = new Uint8Array(W * H);
    const bx = ax + ux * L, by = ay + uy * L;
    const minX = Math.min(ax, bx) - o.reach, maxX = Math.max(ax, bx) + o.reach;
    const minY = Math.min(ay, by) - o.reach, maxY = Math.max(ay, by) + o.reach;
    for (let p = 0; p < count; p++) {
      const x = points[3 * p], y = points[3 * p + 1];
      if (x < minX || x > maxX || y < minY || y > maxY) continue;
      const h = points[3 * p + 2] - z;
      if (h < 0 || h >= top) continue;
      const dx = x - ax, dy = y - ay;
      if (Math.abs(dx * uy - dy * ux) > o.reach) continue;
      const along = dx * ux + dy * uy;
      if (along < 0 || along >= L) continue;
      seen[Math.floor(h / o.cell) * W + Math.min(W - 1, Math.floor(along / o.cell))] = 1;
    }
    // Parts of the empty cells (4-neighbours), above the floor's row.
    const label = new Uint8Array(W * H);
    for (let start = first * W; start < W * (last + 1); start++) {
      if (seen[start] || label[start]) continue;
      const cells = [start];
      label[start] = 1;
      let c0 = W, c1 = 0, r0 = H, r1 = 0;
      for (let q = 0; q < cells.length; q++) {
        const c = cells[q], col = c % W, row = (c - col) / W;
        c0 = Math.min(c0, col); c1 = Math.max(c1, col); r0 = Math.min(r0, row); r1 = Math.max(r1, row);
        for (const m of [col > 0 ? c - 1 : -1, col + 1 < W ? c + 1 : -1, row > first ? c - W : -1, row < last ? c + W : -1]) {
          if (m < 0 || seen[m] || label[m]) continue;
          label[m] = 1;
          cells.push(m);
        }
      }
      if (c0 === 0 || c1 === W - 1 || (r1 === last && !Number.isFinite(ceiling))) continue;  // at the ends, the top
      if (cells.length < o.fill * (c1 - c0 + 1) * (r1 - r0 + 1)) continue;
      const width = (c1 - c0 + 1) * o.cell, height = (r1 - r0 + 1) * o.cell;
      let kind = null;
      if (r0 === first && width >= o.doorWidth[0] && width <= o.doorWidth[1] && (r1 + 1) * o.cell >= o.doorHeight) kind = 'door';
      else if (r0 * o.cell >= o.sill && width >= o.windowSize - 1e-6 && width <= o.maxWindow && height >= o.windowSize - 1e-6) kind = 'window';
      if (kind) found.push({ c0, c1, r0, r1, kind });
    }
    return found;
  };
  const add = (kind, wall, ax, ay, ux, uy, s0, s1, r0, r1) => {
    const x0 = ax + ux * s0, y0 = ay + uy * s0, x1 = ax + ux * s1, y1 = ay + uy * s1;
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    if (openings.some((op) => Math.hypot((op.x0 + op.x1) / 2 - cx, (op.y0 + op.y1) / 2 - cy) < o.same)) return;
    const bottom = r0 === first ? 0 : r0 * o.cell, height = (r1 + 1) * o.cell - bottom;
    openings.push({ kind, wall, s0, s1, bottom: z + bottom, top: z + bottom + height, x0, y0, x1, y1, width: s1 - s0, height });
  };
  segments.forEach((s, index) => {
    const L = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    if (!(L > 1)) return;
    const ux = (s.x1 - s.x0) / L, uy = (s.y1 - s.y0) / L;
    for (const h of holes(s.x0, s.y0, ux, uy, L)) add(h.kind, index, s.x0, s.y0, ux, uy, h.c0 * o.cell, Math.min(L, (h.c1 + 1) * o.cell), h.r0, h.r1);
  });
  // Windows seen through: in an outer wall (the floor on one side of it only: o.floorCells, keys of
  // o.floorCell squares as findFloors gives them), the glass may return points where the window is,
  // but through it the scanner saw what is beyond, 0.3-1.5 m outside (a light well, a sill, the
  // ground): a part of the wall, over a sill, with points beyond it, is a window.
  const floorAt = o.floorCells ? new Set(o.floorCells) : null;
  const onFloor = (x, y) => floorAt.has(Math.floor(x / o.floorCell) * 1048576 + Math.floor(y / o.floorCell));
  if (floorAt) segments.forEach((s, index) => {
    const L = Math.hypot(s.x1 - s.x0, s.y1 - s.y0);
    if (!(L > 1)) return;
    const ux = (s.x1 - s.x0) / L, uy = (s.y1 - s.y0) / L, nx = -uy, ny = ux;
    let left = 0, right = 0, m = 0;
    for (let a = 0.5; a < L; a += 1, m++) {
      const x = s.x0 + ux * a, y = s.y0 + uy * a;
      if (onFloor(x + nx, y + ny)) left++;
      if (onFloor(x - nx, y - ny)) right++;
    }
    const out = left >= 0.6 * m && right <= 0.2 * m ? -1 : right >= 0.6 * m && left <= 0.2 * m ? 1 : 0;
    if (!out) return;
    const W = Math.ceil(L / o.cell), beyond = new Uint8Array(W * H), [near, far] = o.through;
    const xs = [s.x0, s.x1, s.x0 + out * nx * far, s.x1 + out * nx * far], ys = [s.y0, s.y1, s.y0 + out * ny * far, s.y1 + out * ny * far];
    const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
    for (let p = 0; p < count; p++) {
      const x = points[3 * p], y = points[3 * p + 1];
      if (x < minX || x > maxX || y < minY || y > maxY) continue;
      const h = points[3 * p + 2] - z;
      if (h < 0 || h >= top) continue;
      const dx = x - s.x0, dy = y - s.y0, d = out * (dx * nx + dy * ny), along = dx * ux + dy * uy;
      if (d < near || d > far || along < 0 || along >= L) continue;
      beyond[Math.floor(h / o.cell) * W + Math.floor(along / o.cell)] = 1;
    }
    // What is seen through is seen in part (from where the scanner passed): each point's cell grown by
    // `throughGrow` cells, and the window taken as the box of what that covers.
    const g = o.throughGrow, grown = new Uint8Array(W * H);
    for (let c = 0; c < W * H; c++) {
      if (!beyond[c]) continue;
      const col = c % W, row = (c - col) / W;
      for (let rr = Math.max(0, row - g); rr <= Math.min(H - 1, row + g); rr++) grown.fill(1, rr * W + Math.max(0, col - g), rr * W + Math.min(W, col + g + 1));
    }
    beyond.set(grown);
    const label = new Uint8Array(W * H);
    for (let start = first * W; start < W * (last + 1); start++) {
      if (!beyond[start] || label[start]) continue;
      const cells = [start];
      label[start] = 1;
      let c0 = W, c1 = 0, r0 = H, r1 = 0;
      for (let q = 0; q < cells.length; q++) {
        const c = cells[q], col = c % W, row = (c - col) / W;
        c0 = Math.min(c0, col); c1 = Math.max(c1, col); r0 = Math.min(r0, row); r1 = Math.max(r1, row);
        for (let dr = -1; dr <= 1; dr++) for (let dc = -1; dc <= 1; dc++) {
          const rr = row + dr, cc = col + dc, m2 = rr * W + cc;
          if (rr < first || rr > last || cc < 0 || cc >= W || !beyond[m2] || label[m2]) continue;
          label[m2] = 1;
          cells.push(m2);
        }
      }
      const width = (c1 - c0 + 1) * o.cell, height = (r1 - r0 + 1) * o.cell;
      if (c0 === 0 || c1 === W - 1 || r0 * o.cell < o.sill) continue;
      if (width < o.windowSize - 1e-6 || height < o.windowSize - 1e-6 || width > o.maxWindow) continue;
      if (cells.length < o.throughFill * (c1 - c0 + 1) * (r1 - r0 + 1)) continue;
      add('window', index, s.x0, s.y0, ux, uy, c0 * o.cell, Math.min(L, (c1 + 1) * o.cell), r0, r1);
    }
  });
  // Between two walls in line: the opening that parted the wall's line (a window or door reaching
  // above the height the walls were found at), as part of neither (wall -1).
  segments.forEach((a, i) => {
    const La = Math.hypot(a.x1 - a.x0, a.y1 - a.y0);
    if (!(La > 1)) return;
    const ux = (a.x1 - a.x0) / La, uy = (a.y1 - a.y0) / La;
    segments.forEach((b, j) => {
      if (j === i) return;
      const ends = [[b.x0, b.y0], [b.x1, b.y1]].map(([x, y]) => [(x - a.x0) * ux + (y - a.y0) * uy, Math.abs((x - a.x0) * uy - (y - a.y0) * ux)]);
      if (ends.some(([, off]) => off > o.inLine)) return;
      const from = Math.min(ends[0][0], ends[1][0]);
      if (from - La < o.gap[0] || from - La > o.gap[1]) return;  // b starts that far past a's end
      const ax = a.x0 + ux * (La - o.into), ay = a.y0 + uy * (La - o.into), L = from - La + 2 * o.into;
      for (const h of holes(ax, ay, ux, uy, L)) add(h.kind, -1, ax, ay, ux, uy, h.c0 * o.cell, Math.min(L, (h.c1 + 1) * o.cell), h.r0, h.r1);
    });
  });
  // The same opening seen in both faces of a thick wall (two walls side by side, under `faces` apart):
  // the one of the two that overlaps the other along the wall by half of the narrower, kept larger.
  const keep = openings.map(() => true);
  openings.forEach((a, i) => openings.forEach((b, j) => {
    if (i === j || !keep[i] || !keep[j] || a.kind !== b.kind) return;
    const ux = (a.x1 - a.x0) / a.width, uy = (a.y1 - a.y0) / a.width;
    const cx = (b.x0 + b.x1) / 2 - a.x0, cy = (b.y0 + b.y1) / 2 - a.y0;
    if (Math.abs(cx * uy - cy * ux) > o.faces) return;
    const b0 = (b.x0 - a.x0) * ux + (b.y0 - a.y0) * uy, b1 = (b.x1 - a.x0) * ux + (b.y1 - a.y0) * uy;
    const overlap = Math.min(a.width, Math.max(b0, b1)) - Math.max(0, Math.min(b0, b1));
    if (overlap < 0.5 * Math.min(a.width, b.width)) return;
    if (a.width * a.height >= b.width * b.height) keep[j] = false; else keep[i] = false;
  }));
  return openings.filter((_, k) => keep[k]);
}

// Doors and windows edited by hand: [{op: 'door' | 'window' | 'unopen', x, y}] (in the order given,
// in the frame of `segments`: the storey's walls, each with z). 'unopen' takes away the opening
// nearest (x, y) within `reach`; 'door' and 'window' put one in the wall nearest it (within `reach`),
// centred there, `doorWidth` x `doorHeight` on the floor or `windowWidth` x `windowHeight` on a
// `windowSill`, inside the wall's ends and under the ceiling, in place of one it overlaps there.
export const OPENING_EDIT_DEFAULTS = { reach: 0.7, doorWidth: 0.9, doorHeight: 2.0, windowWidth: 1.2, windowHeight: 1.2, windowSill: 0.9, end: 0.1, under: 0.1 };
export function editOpenings(openings, segments, edits, z, ceiling, options = {}) {
  const o = { ...OPENING_EDIT_DEFAULTS, ...options };
  const toSegment = (x, y, ax, ay, bx, by) => {
    const dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
    const u = len2 > 0 ? Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / len2)) : 0;
    return Math.hypot(x - ax - u * dx, y - ay - u * dy);
  };
  let out = openings.slice();
  for (const e of edits || []) {
    if (!Number.isFinite(e.x) || !Number.isFinite(e.y)) continue;
    if (e.op === 'unopen') {
      let best = -1, bestD = o.reach;
      out.forEach((op, k) => {
        const d = toSegment(e.x, e.y, op.x0, op.y0, op.x1, op.y1);
        if (d < bestD) { bestD = d; best = k; }
      });
      if (best >= 0) out.splice(best, 1);
      continue;
    }
    if (e.op !== 'door' && e.op !== 'window') continue;
    let wall = -1, bestD = o.reach;
    segments.forEach((w, k) => {
      const d = toSegment(e.x, e.y, w.x0, w.y0, w.x1, w.y1);
      if (d < bestD) { bestD = d; wall = k; }
    });
    if (wall < 0) continue;
    const w = segments[wall], L = Math.hypot(w.x1 - w.x0, w.y1 - w.y0);
    const room = L - 2 * o.end;
    if (!(room > 0.3)) continue;
    const ux = (w.x1 - w.x0) / L, uy = (w.y1 - w.y0) / L;
    const width = Math.min(e.op === 'door' ? o.doorWidth : o.windowWidth, room);
    const along = (e.x - w.x0) * ux + (e.y - w.y0) * uy;
    const s0 = Math.min(Math.max(along - width / 2, o.end), L - o.end - width), s1 = s0 + width;
    const floor = Number.isFinite(w.z) ? w.z : z;
    const free = Number.isFinite(ceiling) ? ceiling - floor - o.under : Infinity;
    const bottom = e.op === 'door' ? 0 : Math.min(o.windowSill, Math.max(0, free - 0.3));
    const height = Math.max(0.3, Math.min(e.op === 'door' ? o.doorHeight : o.windowHeight, free - bottom));
    const made = { kind: e.op, wall, s0, s1, bottom: floor + bottom, top: floor + bottom + height,
      x0: w.x0 + ux * s0, y0: w.y0 + uy * s0, x1: w.x0 + ux * s1, y1: w.y0 + uy * s1, width, height, hand: true,
      ...(Number.isFinite(w.z) ? { z: w.z } : {}), ...(w.storey !== undefined ? { storey: w.storey } : {}) };
    // One already there (on this wall's line, overlapping it) gives way.
    out = out.filter((op) => {
      const a = (op.x0 - w.x0) * ux + (op.y0 - w.y0) * uy, b = (op.x1 - w.x0) * ux + (op.y1 - w.y0) * uy;
      const off = Math.max(Math.abs((op.x0 - w.x0) * uy - (op.y0 - w.y0) * ux), Math.abs((op.x1 - w.x0) * uy - (op.y1 - w.y0) * ux));
      return !(off < 0.3 && Math.max(a, b) > s0 && Math.min(a, b) < s1);
    });
    out.push(made);
  }
  return out;
}
