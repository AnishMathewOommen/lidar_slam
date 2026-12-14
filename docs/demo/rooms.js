// Rooms of a storey: its floor split by its walls, each with its area and outline.
//
// The floor is where the storey's points lie at its floor's height (on a grid of `cell` squares,
// small gaps closed, holes under furniture filled), within `reach` of the floor found by
// findFloors; the walls (segments, `wallHalf` either side) cut it. A doorway is a gap in the walls
// narrower than `door`: the parts of the floor farther than door / 2 from a wall or the floor's
// edge are the rooms' cores, apart from each other at doorways, and each core grows back over the
// floor around it. The area is the floor a room holds (to the walls' lines); the
// outline its edge, simplified to `simplify`.
//
// BSD-2-Clause, part of the lidarslam browser demo.

export const ROOM_DEFAULTS = {
  cell: 0.1, layer: 0.1, reach: 1.0, wallHalf: 0.03, door: 0.9, close: 0.2, maxHole: 4, minCore: 0.5, minArea: 1.5, simplify: 0.12,
  solid: 5, solidFrom: 1.0, solidTo: 1.9, removed: null, removedHalf: 0.25, ceilingFrom: 1.9, ceilingShare: 0.3,
};

const SQRT2 = Math.SQRT2;

// The distance (in cells) from each cell to the nearest cell of `target` (a chamfer transform;
// outside the grid counts as no target).
function distanceTo(target, W, H) {
  const d = new Float32Array(W * H);
  for (let c = 0; c < W * H; c++) d[c] = target[c] ? 0 : Infinity;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const c = y * W + x;
    if (d[c] === 0) continue;
    let v = d[c];
    if (x > 0) v = Math.min(v, d[c - 1] + 1);
    if (y > 0) {
      v = Math.min(v, d[c - W] + 1);
      if (x > 0) v = Math.min(v, d[c - W - 1] + SQRT2);
      if (x + 1 < W) v = Math.min(v, d[c - W + 1] + SQRT2);
    }
    d[c] = v;
  }
  for (let y = H - 1; y >= 0; y--) for (let x = W - 1; x >= 0; x--) {
    const c = y * W + x;
    if (d[c] === 0) continue;
    let v = d[c];
    if (x + 1 < W) v = Math.min(v, d[c + 1] + 1);
    if (y + 1 < H) {
      v = Math.min(v, d[c + W] + 1);
      if (x + 1 < W) v = Math.min(v, d[c + W + 1] + SQRT2);
      if (x > 0) v = Math.min(v, d[c + W - 1] + SQRT2);
    }
    d[c] = v;
  }
  return d;
}

// Connected parts (4-neighbours) of the cells where `inside(c)`: a label per cell (0: none) and
// each part's cells.
function components(W, H, inside) {
  const label = new Int32Array(W * H), parts = [];
  for (let s = 0; s < W * H; s++) {
    if (label[s] || !inside(s)) continue;
    const cells = [s];
    label[s] = parts.length + 1;
    for (let q = 0; q < cells.length; q++) {
      const c = cells[q], x = c % W;
      for (const n of [x > 0 ? c - 1 : -1, x + 1 < W ? c + 1 : -1, c - W, c + W]) {
        if (n < 0 || n >= W * H || label[n] || !inside(n)) continue;
        label[n] = label[s];
        cells.push(n);
      }
    }
    parts.push(cells);
  }
  return { label, parts };
}

// The outline of the cells labelled `l`: its outer boundary on the grid's corners (anticlockwise).
function outline(label, W, H, l) {
  const at = (x, y) => x >= 0 && y >= 0 && x < W && y < H && label[y * W + x] === l;
  const next = new Map();  // corner -> the boundary edges leaving it (the room on their left)
  const corner = (x, y) => y * (W + 1) + x;
  const add = (x0, y0, x1, y1) => {
    const k = corner(x0, y0);
    if (!next.has(k)) next.set(k, []);
    next.get(k).push(corner(x1, y1));
  };
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    if (!at(x, y)) continue;
    if (!at(x, y - 1)) add(x, y, x + 1, y);
    if (!at(x + 1, y)) add(x + 1, y, x + 1, y + 1);
    if (!at(x, y + 1)) add(x + 1, y + 1, x, y + 1);
    if (!at(x - 1, y)) add(x, y + 1, x, y);
  }
  let best = null, bestArea = 0;
  for (const start of next.keys()) {
    while (next.get(start).length) {
      const ring = [];
      let k = start;
      do {
        ring.push([k % (W + 1), Math.floor(k / (W + 1))]);
        k = next.get(k).pop();
      } while (k !== start && next.get(k) && next.get(k).length);
      let area = 0;
      for (let i = 0; i < ring.length; i++) {
        const [ax, ay] = ring[i], [bx, by] = ring[(i + 1) % ring.length];
        area += ax * by - bx * ay;
      }
      if (area / 2 > bestArea) { bestArea = area / 2; best = ring; }
    }
  }
  return best || [];
}

// Douglas-Peucker on an open polyline.
function simplifyLine(points, tolerance) {
  if (points.length < 3) return points;
  const [ax, ay] = points[0], [bx, by] = points[points.length - 1];
  const len = Math.hypot(bx - ax, by - ay);
  let far = 0, index = 0;
  for (let i = 1; i < points.length - 1; i++) {
    const [px, py] = points[i];
    const d = len > 0 ? Math.abs((bx - ax) * (ay - py) - (ax - px) * (by - ay)) / len : Math.hypot(px - ax, py - ay);
    if (d > far) { far = d; index = i; }
  }
  if (far <= tolerance) return [points[0], points[points.length - 1]];
  return [...simplifyLine(points.slice(0, index + 1), tolerance).slice(0, -1), ...simplifyLine(points.slice(index), tolerance)];
}
// A closed ring simplified: split at its first corner and the corner farthest from it.
function simplifyRing(ring, tolerance) {
  if (ring.length < 4) return ring;
  let far = 0, index = 0;
  for (let i = 1; i < ring.length; i++) {
    const d = Math.hypot(ring[i][0] - ring[0][0], ring[i][1] - ring[0][1]);
    if (d > far) { far = d; index = i; }
  }
  const a = simplifyLine(ring.slice(0, index + 1), tolerance), b = simplifyLine([...ring.slice(index), ring[0]], tolerance);
  return [...a.slice(0, -1), ...b.slice(0, -1)];
}

// The median of a room's ceiling heights (the cells that saw one), if enough of its cells did.
function heightOf(tops, cells, share) {
  if (tops.length < share * cells) return null;
  const sorted = Float64Array.from(tops).sort();
  return Math.round(sorted[sorted.length >> 1] * 100) / 100;
}

// points: the storey's xyz; z: its floor's height; segments: its walls; floorCells: keys
// (i * 1048576 + j; an array or a set) of the `floorCell` squares findFloors saw this floor in. The rooms, the
// largest first: [{area (m²), x, y (a point well inside, for its name), outline: [[x, y], ...],
// height (m, floor to ceiling: the median over its cells of the highest point above `ceilingFrom`;
// null when under `ceilingShare` of its cells saw one)}].
export function findRooms(points, z, segments, floorCells, floorCell, options = {}) {
  const o = { ...ROOM_DEFAULTS, ...options };
  const coarse = [...(floorCells || [])].map((k) => { const i = Math.round(k / 1048576); return [i, k - i * 1048576]; });
  if (!coarse.length) return [];
  let iMin = Infinity, iMax = -Infinity, jMin = Infinity, jMax = -Infinity;
  for (const [i, j] of coarse) { iMin = Math.min(iMin, i); iMax = Math.max(iMax, i); jMin = Math.min(jMin, j); jMax = Math.max(jMax, j); }
  const margin = o.reach + 2 * o.cell;
  const x0 = Math.floor((iMin * floorCell - margin) / o.cell) * o.cell, y0 = Math.floor((jMin * floorCell - margin) / o.cell) * o.cell;
  const W = Math.ceil(((iMax + 1) * floorCell + margin - x0) / o.cell), H = Math.ceil(((jMax + 1) * floorCell + margin - y0) / o.cell);
  if (W * H > 4e7) return [];
  const cellOf = (x, y) => {
    const cx = Math.floor((x - x0) / o.cell), cy = Math.floor((y - y0) / o.cell);
    return cx >= 0 && cy >= 0 && cx < W && cy < H ? cy * W + cx : -1;
  };
  // Within reach of the floor found.
  const near = new Uint8Array(W * H);
  const r = Math.round(o.reach / o.cell), per = Math.round(floorCell / o.cell);
  for (const [i, j] of coarse) {
    const cx = Math.round((i * floorCell - x0) / o.cell), cy = Math.round((j * floorCell - y0) / o.cell);
    for (let y = Math.max(0, cy - r); y < Math.min(H, cy + per + r); y++) near.fill(1, y * W + Math.max(0, cx - r), y * W + Math.min(W, cx + per + r));
  }
  // The points at the floor's height, small gaps closed.
  const seen = new Uint8Array(W * H);
  for (let p = 0; p < points.length / 3; p++) {
    if (Math.abs(points[3 * p + 2] - z) > o.layer) continue;
    const c = cellOf(points[3 * p], points[3 * p + 1]);
    if (c >= 0) seen[c] = 1;
  }
  const close = o.close / o.cell;
  const grown = distanceTo(seen, W, H);
  const dilated = Uint8Array.from(grown, (d) => (d <= close ? 1 : 0));
  const shrunk = distanceTo(Uint8Array.from(dilated, (v) => 1 - v), W, H);
  const floor = new Uint8Array(W * H);
  for (let c = 0; c < W * H; c++) floor[c] = shrunk[c] > close && near[c] ? 1 : 0;
  // The cells within `half` of a segment, each given to fn.
  const raster = (s, half, fn) => {
    const dx = s.x1 - s.x0, dy = s.y1 - s.y0, len2 = dx * dx + dy * dy;
    const ax = Math.floor((Math.min(s.x0, s.x1) - half - x0) / o.cell), bx = Math.ceil((Math.max(s.x0, s.x1) + half - x0) / o.cell);
    const ay = Math.floor((Math.min(s.y0, s.y1) - half - y0) / o.cell), by = Math.ceil((Math.max(s.y0, s.y1) + half - y0) / o.cell);
    for (let cy = Math.max(0, ay); cy <= Math.min(H - 1, by); cy++) for (let cx = Math.max(0, ax); cx <= Math.min(W - 1, bx); cx++) {
      const px = x0 + (cx + 0.5) * o.cell, py = y0 + (cy + 0.5) * o.cell;
      const t = len2 > 0 ? Math.max(0, Math.min(1, ((px - s.x0) * dx + (py - s.y0) * dy) / len2)) : 0;
      if (Math.hypot(px - s.x0 - t * dx, py - s.y0 - t * dy) <= half) fn(cy * W + cx);
    }
  };
  // The walls cut it.
  const wall = new Uint8Array(W * H);
  const half = o.wallHalf + o.cell / 2;
  for (const s of segments) raster(s, half, (c) => { wall[c] = 1; });
  for (let c = 0; c < W * H; c++) if (wall[c]) floor[c] = 0;
  // Holes in the floor (under furniture) that the floor and walls close in.
  const maxHole = o.maxHole / (o.cell * o.cell);
  for (const hole of components(W, H, (c) => !floor[c] && !wall[c]).parts) {
    if (hole.length > maxHole) continue;
    if (hole.some((c) => c % W === 0 || c % W === W - 1 || c < W || c >= W * (H - 1))) continue;
    for (const c of hole) floor[c] = 1;
  }
  // Whatever stands between knee and door height (walls not found as lines, cupboards) parts rooms
  // too, but its floor is theirs.
  const solid = new Uint8Array(W * H);
  if (o.solid) {
    const hits = new Uint16Array(W * H);
    for (let p = 0; p < points.length / 3; p++) {
      const h = points[3 * p + 2] - z;
      if (h < o.solidFrom || h > o.solidTo) continue;
      const c = cellOf(points[3 * p], points[3 * p + 1]);
      if (c >= 0 && hits[c] < 65535) hits[c]++;
    }
    for (let c = 0; c < W * H; c++) if (hits[c] >= o.solid && near[c] && !wall[c]) solid[c] = 1;
  }
  // Walls removed by hand (o.removed: segments): what stands there no longer parts rooms, and the floor
  // under it is theirs.
  for (const sg of o.removed || []) {
    raster(sg, o.removedHalf + o.cell / 2, (c) => { solid[c] = 0; });
    raster(sg, half, (c) => { if (near[c] && !wall[c]) floor[c] = 1; });
  }
  const open = Uint8Array.from(floor, (v, c) => (v && !solid[c] ? 1 : 0));
  // The cores, apart at doorways; each grown back over the open floor (nearest core first), then
  // over what stands on it.
  const depth = distanceTo(Uint8Array.from(open, (v) => 1 - v), W, H);
  const coreDepth = o.door / 2 / o.cell;
  const cores = components(W, H, (c) => open[c] && depth[c] > coreDepth);
  const label = new Int32Array(W * H);
  let queue = [];
  const minCore = o.minCore / (o.cell * o.cell);
  let n = 0;
  for (const part of cores.parts) {
    if (part.length < minCore) continue;
    n++;
    for (const c of part) { label[c] = n; queue.push(c); }
  }
  const grow = (allowed) => {
    for (let q = 0; q < queue.length; q++) {
      const c = queue[q], x = c % W;
      for (const m of [x > 0 ? c - 1 : -1, x + 1 < W ? c + 1 : -1, c - W, c + W]) {
        if (m < 0 || m >= W * H || label[m] || !allowed(m)) continue;
        label[m] = label[c];
        queue.push(m);
      }
    }
  };
  grow((c) => open[c]);
  queue = [];
  for (let c = 0; c < W * H; c++) if (label[c]) queue.push(c);
  grow((c) => floor[c] || solid[c]);
  // And into the walls' cells, up to their lines (a scanned wall's line is on its face).
  for (let step = 0; step < Math.round(half / o.cell); step++) {
    const front = [];
    for (let c = 0; c < W * H; c++) {
      if (!wall[c] || label[c] || !near[c]) continue;
      const x = c % W;
      for (const m of [x > 0 ? c - 1 : -1, x + 1 < W ? c + 1 : -1, c - W, c + W]) {
        if (m >= 0 && m < W * H && label[m] && !wall[m]) { front.push([c, label[m]]); break; }
      }
    }
    for (const [c, l] of front) label[c] = l;
  }
  const rooms = Array.from({ length: n }, (_, k) => ({ l: k + 1, cells: 0, best: -1, deepest: -1 }));
  for (let c = 0; c < W * H; c++) {
    if (!label[c]) continue;
    const room = rooms[label[c] - 1];
    room.cells++;
    if (depth[c] > room.deepest) { room.deepest = depth[c]; room.best = c; }
  }
  // Its ceiling: the highest point over each of its cells.
  const top = new Float32Array(W * H).fill(-Infinity);
  for (let p = 0; p < points.length / 3; p++) {
    const h = points[3 * p + 2] - z;
    if (h < o.ceilingFrom) continue;
    const c = cellOf(points[3 * p], points[3 * p + 1]);
    if (c >= 0 && label[c] && h > top[c]) top[c] = h;
  }
  const tops = rooms.map(() => []);
  for (let c = 0; c < W * H; c++) if (label[c] && top[c] > -Infinity) tops[label[c] - 1].push(top[c]);
  const minArea = o.minArea / (o.cell * o.cell);
  return rooms.filter((room) => room.cells >= minArea).sort((a, b) => b.cells - a.cells).map((room) => {
    const ring = simplifyRing(outline(label, W, H, room.l), o.simplify / o.cell);
    return {
      area: room.cells * o.cell * o.cell,
      x: x0 + (room.best % W + 0.5) * o.cell,
      y: y0 + (Math.floor(room.best / W) + 0.5) * o.cell,
      outline: ring.map(([cx, cy]) => [x0 + cx * o.cell, y0 + cy * o.cell]),
      height: heightOf(tops[room.l - 1], room.cells, o.ceilingShare),
    };
  });
}

// A room's name as given by hand: on one line, at most ROOM_NAME_MAX characters.
export const ROOM_NAME_MAX = 40;
export const roomName = (name) => [...String(name ?? '').replace(/[\u0000-\u001f\u007f]+/g, ' ').trim()].slice(0, ROOM_NAME_MAX).join('').trim();
// Whether (x, y) is inside the ring.
export function insideRing(x, y, ring) {
  let inside = false;
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
    const [xi, yi] = ring[i], [xj, yj] = ring[j];
    if ((yi > y) !== (yj > y) && x < xi + ((y - yi) * (xj - xi)) / (yj - yi)) inside = !inside;
  }
  return inside;
}
// Names given by hand ([{x, y, name}], in the order given): each names the room it is in (on its
// outline); an empty one gives the room its number back. The rooms are named 1, 2, ... in order.
export function nameRooms(rooms, names) {
  for (const n of names || []) {
    const k = rooms.findIndex((r) => r.outline && insideRing(n.x, n.y, r.outline));
    if (k >= 0) rooms[k].name = roomName(n.name) || String(k + 1);
  }
  return rooms;
}

// Rooms (findRooms', named, each with its floor's height z and its storey) as CSV: storey, room,
// area (m²), the floor's height and a point inside it (in the frame of the points: the saved one).
const csvField = (v) => (/[",\n\r]/.test(String(v)) ? `"${String(v).replace(/"/g, '""')}"` : String(v));
export function roomsCsv(rooms) {
  const lines = ['storey,room,area_m2,height_m,floor_z,x,y'];
  for (const r of rooms) {
    lines.push([(r.storey | 0) + 1, csvField(r.name), r.area.toFixed(2), Number.isFinite(r.height) ? r.height.toFixed(2) : '', (r.z || 0).toFixed(3),
      r.x.toFixed(3), r.y.toFixed(3)].join(','));
  }
  return lines.join('\n') + '\n';
}
