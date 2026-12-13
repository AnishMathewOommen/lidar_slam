// Doors and windows: the openings in a storey's walls.
//
// Each wall is looked at face on: the storey's points within `reach` of its plane (either side) on
// a grid of `cell` squares along it and up from the floor. An opening is a hole in what that grid
// sees: a part of it with no point, nearly rectangular (`fill`), inside the wall (not at its ends)
// and under its top. One standing on the floor, `doorWidth` wide and at least `doorHeight` high, is
// a door; one with a sill (at least `sill` up), at least `windowSize` wide and high, a window.
// Looking `reach` either side keeps a part of a wall hidden behind a cupboard from being taken for
// an opening (the cupboard is there), while a doorway or a window leaves the space empty.
//
// BSD-2-Clause, part of the lidarslam browser demo.

export const OPENING_DEFAULTS = {
  cell: 0.1, reach: 0.2, fill: 0.75, doorWidth: [0.6, 2.5], doorHeight: 1.8, sill: 0.3, windowSize: 0.4, maxWindow: 4, top: 3.5, same: 0.4,
  inLine: 0.15, gap: [0.4, 4], into: 0.3,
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
      else if (r0 * o.cell >= o.sill && width >= o.windowSize && width <= o.maxWindow && height >= o.windowSize) kind = 'window';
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
  return openings;
}
