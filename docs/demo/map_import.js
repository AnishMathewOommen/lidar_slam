// Opens saved maps in the page: point clouds (PCD ascii / binary / binary_compressed, PLY ascii /
// binary little- or big-endian, LAS 1.0-1.4 point formats 0-10), a TUM trajectory, and an Autoware
// map (a folder or zip with pointcloud_map/*.pcd, map_projector_info.yaml, lanelet2_map.osm), so
// the quality check, the OpenStreetMap view and the exports work on maps made elsewhere too.
// No library; LAZ is not supported (it needs LASzip).
//
//   await openMapFiles([File | { name, bytes }]) ->
//     { points: Float32Array xyz, sources: [name], trajectory: { times, positions } | null,
//       origin: { latitude, longitude } | null, lanelet2: text | null, skipped: [{ name, reason }] }
//   parsePcd(bytes), parsePly(bytes), parseLas(bytes) -> Float32Array xyz (finite points)
//   parseTum(text), parseProjectorInfo(text), lzfDecompress(src, size), zipEntryList(bytes)

const utf8 = new TextDecoder();
export const MAP_EXTENSIONS = /\.(pcd|ply|las|laz|tum|txt|yaml|osm|zip)$/i;
const CLOUD = /\.(pcd|ply|las)$/i;

const SIZES = { F: { 4: 'Float32', 8: 'Float64' }, U: { 1: 'Uint8', 2: 'Uint16', 4: 'Uint32', 8: 'BigUint64' },
  I: { 1: 'Int8', 2: 'Int16', 4: 'Int32', 8: 'BigInt64' } };
const getter = (dv, type, size) => {
  const name = SIZES[type] && SIZES[type][size];
  if (!name) throw new Error(`unsupported field type ${type}${size}`);
  const get = dv[`get${name}`].bind(dv);
  return name.startsWith('Big') ? (o, le) => Number(get(o, le)) : get;
};
function finite(xyz, n) {
  let k = 0;
  for (let i = 0; i < n; i++) {
    const x = xyz[i * 3], y = xyz[i * 3 + 1], z = xyz[i * 3 + 2];
    if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)) {
      xyz[k * 3] = x; xyz[k * 3 + 1] = y; xyz[k * 3 + 2] = z;
      k++;
    }
  }
  return xyz.subarray(0, k * 3);
}

// ------------------------------------------------------------------------------------ PCD ---
// LZF (liblzf), as PCL's binary_compressed uses it.
export function lzfDecompress(src, size) {
  const out = new Uint8Array(size);
  let ip = 0, op = 0;
  while (ip < src.length) {
    const ctrl = src[ip++];
    if (ctrl < 32) {
      const len = ctrl + 1;
      out.set(src.subarray(ip, ip + len), op);
      ip += len;
      op += len;
    } else {
      let len = ctrl >> 5;
      if (len === 7) len += src[ip++];
      let ref = op - ((ctrl & 0x1f) << 8) - src[ip++] - 1;
      if (ref < 0) throw new Error('PCD: corrupt LZF data');
      for (len += 2; len > 0; len--) out[op++] = out[ref++];
    }
  }
  if (op !== size) throw new Error(`PCD: LZF data is ${op} bytes, expected ${size}`);
  return out;
}

export function parsePcd(bytes) {
  const marker = 'DATA ';
  let p = 0;
  const header = {};
  for (;;) {
    const nl = bytes.indexOf(10, p);
    if (nl < 0) throw new Error('PCD: no DATA line');
    const line = utf8.decode(bytes.subarray(p, nl)).trim();
    p = nl + 1;
    if (!line || line.startsWith('#')) continue;
    const [key, ...rest] = line.split(/\s+/);
    header[key.toUpperCase()] = rest;
    if (line.startsWith(marker)) break;
  }
  const fields = header.FIELDS;
  const size = header.SIZE.map(Number);
  const type = header.TYPE;
  const count = (header.COUNT || fields.map(() => '1')).map(Number);
  const n = Number(header.POINTS ? header.POINTS[0] : Number(header.WIDTH[0]) * Number(header.HEIGHT[0]));
  const at = (name) => fields.indexOf(name);
  const ix = at('x'), iy = at('y'), iz = at('z');
  if (ix < 0 || iy < 0 || iz < 0) throw new Error('PCD: no x, y, z fields');
  const data = header.DATA[0];
  const xyz = new Float32Array(n * 3);
  if (data === 'ascii') {
    const lines = utf8.decode(bytes.subarray(p)).split('\n');
    const column = (f) => fields.slice(0, f).reduce((s, _, k) => s + count[k], 0);
    const cx = column(ix), cy = column(iy), cz = column(iz);
    let k = 0;
    for (const line of lines) {
      if (k >= n) break;
      const v = line.trim().split(/\s+/);
      if (v.length < 3 || v[0] === '') continue;
      xyz[k * 3] = Number(v[cx]); xyz[k * 3 + 1] = Number(v[cy]); xyz[k * 3 + 2] = Number(v[cz]);
      k++;
    }
    return finite(xyz, k);
  }
  const offsets = [];
  let step = 0;
  for (let f = 0; f < fields.length; f++) { offsets.push(step); step += size[f] * count[f]; }
  const reads = [ix, iy, iz];
  if (data === 'binary') {
    const body = bytes.subarray(p, p + n * step);
    const dv = new DataView(body.buffer, body.byteOffset, body.byteLength);
    const gets = reads.map((f) => getter(dv, type[f], size[f]));
    for (let i = 0; i < n; i++) {
      for (let k = 0; k < 3; k++) xyz[i * 3 + k] = gets[k](i * step + offsets[reads[k]], true);
    }
    return finite(xyz, n);
  }
  if (data === 'binary_compressed') {
    const dv0 = new DataView(bytes.buffer, bytes.byteOffset + p, 8);
    const compressed = dv0.getUint32(0, true);
    const uncompressed = dv0.getUint32(4, true);
    const raw = lzfDecompress(bytes.subarray(p + 8, p + 8 + compressed), uncompressed);
    const dv = new DataView(raw.buffer);
    // Field-major: every point's first field, then every point's second, ...
    const starts = [];
    let s = 0;
    for (let f = 0; f < fields.length; f++) { starts.push(s); s += size[f] * count[f] * n; }
    const gets = reads.map((f) => getter(dv, type[f], size[f]));
    for (let i = 0; i < n; i++) {
      for (let k = 0; k < 3; k++) {
        const f = reads[k];
        xyz[i * 3 + k] = gets[k](starts[f] + i * size[f] * count[f], true);
      }
    }
    return finite(xyz, n);
  }
  throw new Error(`PCD: DATA ${data} is not supported`);
}

// ------------------------------------------------------------------------------------ PLY ---
const PLY_TYPES = { char: ['I', 1], int8: ['I', 1], uchar: ['U', 1], uint8: ['U', 1], short: ['I', 2], int16: ['I', 2],
  ushort: ['U', 2], uint16: ['U', 2], int: ['I', 4], int32: ['I', 4], uint: ['U', 4], uint32: ['U', 4],
  float: ['F', 4], float32: ['F', 4], double: ['F', 8], float64: ['F', 8] };
export function parsePly(bytes) {
  const end = utf8.decode(bytes.subarray(0, Math.min(bytes.length, 65536))).indexOf('end_header');
  if (end < 0) throw new Error('PLY: no end_header');
  const headerText = utf8.decode(bytes.subarray(0, end));
  const bodyStart = bytes.indexOf(10, end) + 1;
  let format = 'ascii';
  const elements = [];
  for (const line of headerText.split('\n').map((l) => l.trim())) {
    const w = line.split(/\s+/);
    if (w[0] === 'format') format = w[1];
    else if (w[0] === 'element') elements.push({ name: w[1], count: Number(w[2]), props: [] });
    else if (w[0] === 'property') {
      if (w[1] === 'list') elements[elements.length - 1].props.push({ list: true, countType: w[2], type: w[3], name: w[4] });
      else elements[elements.length - 1].props.push({ type: w[1], name: w[2] });
    }
  }
  const vertex = elements.find((e) => e.name === 'vertex');
  if (!vertex) throw new Error('PLY: no vertex element');
  const n = vertex.count;
  const xyz = new Float32Array(n * 3);
  const want = ['x', 'y', 'z'].map((name) => vertex.props.findIndex((q) => q.name === name));
  if (want.some((k) => k < 0)) throw new Error('PLY: no x, y, z properties');
  if (format === 'ascii') {
    const lines = utf8.decode(bytes.subarray(bodyStart)).split('\n');
    let line = 0;
    for (const e of elements) {
      if (e === vertex) break;
      line += e.count;  // elements before the vertices (rare)
    }
    for (let i = 0; i < n; i++) {
      const v = lines[line + i].trim().split(/\s+/);
      for (let k = 0; k < 3; k++) xyz[i * 3 + k] = Number(v[want[k]]);
    }
    return finite(xyz, n);
  }
  const little = format === 'binary_little_endian';
  if (!little && format !== 'binary_big_endian') throw new Error(`PLY: format ${format} is not supported`);
  if (elements[0] !== vertex) throw new Error('PLY: the vertices must come first');
  if (vertex.props.some((q) => q.list)) throw new Error('PLY: list properties on vertices are not supported');
  const dv = new DataView(bytes.buffer, bytes.byteOffset + bodyStart);
  let step = 0;
  const offsets = vertex.props.map((q) => { const o = step; step += PLY_TYPES[q.type][1]; return o; });
  const gets = want.map((k) => getter(dv, ...PLY_TYPES[vertex.props[k].type]));
  for (let i = 0; i < n; i++) {
    for (let k = 0; k < 3; k++) xyz[i * 3 + k] = gets[k](i * step + offsets[want[k]], little);
  }
  return finite(xyz, n);
}

// ------------------------------------------------------------------------------------ LAS ---
export function parseLas(bytes) {
  if (utf8.decode(bytes.subarray(0, 4)) !== 'LASF') throw new Error('LAS: not a LAS file');
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const minor = bytes[25];
  const offsetToPoints = dv.getUint32(96, true);
  const formatId = bytes[104];
  if (formatId & 0x80) throw new Error('LAZ (compressed LAS) cannot be opened here; save the map as LAS');
  const recordLength = dv.getUint16(105, true);
  let n = dv.getUint32(107, true);
  if (minor >= 4 && n === 0) n = Number(dv.getBigUint64(247, true));
  const scale = [dv.getFloat64(131, true), dv.getFloat64(139, true), dv.getFloat64(147, true)];
  const offset = [dv.getFloat64(155, true), dv.getFloat64(163, true), dv.getFloat64(171, true)];
  const xyz = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    const at = offsetToPoints + i * recordLength;
    for (let k = 0; k < 3; k++) xyz[i * 3 + k] = dv.getInt32(at + k * 4, true) * scale[k] + offset[k];
  }
  return finite(xyz, n);
}

// --------------------------------------------------------------------------- side files ---
// A TUM trajectory: time x y z qx qy qz qw per line.
export function parseTum(text) {
  const rows = text.split('\n').map((l) => l.trim()).filter((l) => l && !l.startsWith('#')).map((l) => l.split(/\s+/).map(Number))
    .filter((r) => r.length >= 4 && r.every(Number.isFinite));
  if (!rows.length) return null;
  return { times: Float64Array.from(rows.map((r) => r[0])), positions: Float64Array.from(rows.flatMap((r) => [r[1], r[2], r[3]])) };
}
// map_projector_info.yaml: the LocalCartesian origin, or null (Local, MGRS, ...).
export function parseProjectorInfo(text) {
  const type = /projector_type:\s*(\S+)/.exec(text);
  const lat = /latitude:\s*([-\d.eE+]+)/.exec(text);
  const lon = /longitude:\s*([-\d.eE+]+)/.exec(text);
  if (!type || !/LocalCartesian/i.test(type[1]) || !lat || !lon) return null;
  return { latitude: Number(lat[1]), longitude: Number(lon[1]), altitude: 0 };
}

// ------------------------------------------------------------------------------------ zip ---
// The entries of a zip in memory: [{ name, method, compressedSize, size, dataOffset }].
export function zipEntryList(bytes) {
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let eocd = -1;
  for (let i = bytes.length - 22; i >= Math.max(0, bytes.length - 65558); i--) {
    if (dv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
  }
  if (eocd < 0) throw new Error('not a zip file');
  const count = dv.getUint16(eocd + 10, true);
  let p = dv.getUint32(eocd + 16, true);
  const entries = [];
  for (let k = 0; k < count; k++) {
    const method = dv.getUint16(p + 10, true);
    const compressedSize = dv.getUint32(p + 20, true);
    const size = dv.getUint32(p + 24, true);
    const nameLen = dv.getUint16(p + 28, true);
    const extraLen = dv.getUint16(p + 30, true);
    const commentLen = dv.getUint16(p + 32, true);
    const local = dv.getUint32(p + 42, true);
    const name = utf8.decode(bytes.subarray(p + 46, p + 46 + nameLen));
    const dataOffset = local + 30 + dv.getUint16(local + 26, true) + dv.getUint16(local + 28, true);
    entries.push({ name, method, compressedSize, size, dataOffset });
    p += 46 + nameLen + extraLen + commentLen;
  }
  return entries;
}
async function zipEntryBytes(bytes, entry) {
  const raw = bytes.subarray(entry.dataOffset, entry.dataOffset + entry.compressedSize);
  if (entry.method === 0) return raw;
  if (entry.method !== 8) throw new Error(`${entry.name}: zip method ${entry.method} is not supported`);
  const stream = new Blob([raw]).stream().pipeThrough(new DecompressionStream('deflate-raw'));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

// ------------------------------------------------------------------------------- opening ---
const base = (name) => name.split('/').pop();
export async function openMapFiles(files) {
  const items = [];
  for (const f of files) {
    // { name, bytes } from the checks, or a File (whose Blob.bytes is a method in new browsers).
    const bytes = f.bytes instanceof Uint8Array ? f.bytes : new Uint8Array(await f.arrayBuffer());
    const name = f.webkitRelativePath || f.name;
    if (/\.zip$/i.test(name)) {
      for (const e of zipEntryList(bytes)) {
        if (!e.name.endsWith('/') && MAP_EXTENSIONS.test(e.name)) items.push({ name: e.name, bytes: await zipEntryBytes(bytes, e) });
      }
    } else {
      items.push({ name, bytes });
    }
  }
  // An Autoware map: the tiles of pointcloud_map/ (or files named like tiles, <x>_<y>.pcd, when
  // picked one by one), not the whole-map copy map.pcd beside them.
  const isTile = (name) => /pointcloud_map\/[^/]+\.pcd$/i.test(name) || /^-?\d+_-?\d+\.pcd$/i.test(base(name));
  const tiles = items.some((i) => isTile(i.name));
  const clouds = [];
  const sources = [];
  const skipped = [];
  let trajectory = null, origin = null, lanelet2 = null;
  for (const item of items) {
    const name = base(item.name);
    try {
      if (CLOUD.test(name)) {
        if (tiles && !isTile(item.name)) { skipped.push({ name: item.name, reason: 'whole-map copy of the tiles' }); continue; }
        const parse = /\.pcd$/i.test(name) ? parsePcd : /\.ply$/i.test(name) ? parsePly : parseLas;
        clouds.push(parse(item.bytes));
        sources.push(item.name);
      } else if (/\.laz$/i.test(name)) {
        skipped.push({ name: item.name, reason: 'laz' });
      } else if (/\.(tum|txt)$/i.test(name)) {
        trajectory = parseTum(utf8.decode(item.bytes)) || trajectory;
      } else if (/map_projector_info\.yaml$/i.test(name)) {
        origin = parseProjectorInfo(utf8.decode(item.bytes));
      } else if (/\.osm$/i.test(name)) {
        lanelet2 = utf8.decode(item.bytes);
      }
    } catch (e) {
      skipped.push({ name: item.name, reason: e.message });
    }
  }
  const total = clouds.reduce((s, c) => s + c.length, 0);
  const points = new Float32Array(total);
  let at = 0;
  for (const c of clouds) { points.set(c, at); at += c.length; }
  return { points, sources, trajectory, origin, lanelet2, skipped };
}

// Is this upload a saved map rather than a bag? Point-cloud files, or a zip of them without bag
// storage files; a zip is judged by its central directory alone (read from the end of the File),
// so a multi-GB rosbag zip is not read into memory.
export async function isMapUpload(files) {
  const list = [...files];
  const name = (f) => f.webkitRelativePath || f.name;
  if (list.some((f) => /\.(db3|mcap|bag)$/i.test(name(f)))) return false;
  if (list.some((f) => /\.(pcd|ply|las|laz)$/i.test(name(f)))) return true;
  for (const f of list.filter((x) => /\.zip$/i.test(name(x)) && x.slice)) {
    const tail = new Uint8Array(await f.slice(Math.max(0, f.size - 65558)).arrayBuffer());
    const dv = new DataView(tail.buffer);
    let eocd = -1;
    for (let i = tail.length - 22; i >= 0; i--) if (dv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
    if (eocd < 0) continue;
    const cdSize = dv.getUint32(eocd + 12, true);
    const cdOffset = dv.getUint32(eocd + 16, true);
    if (cdOffset === 0xffffffff) return false;  // ZIP64: a big zip, a bag
    const cd = new Uint8Array(await f.slice(cdOffset, cdOffset + cdSize).arrayBuffer());
    // The names run into the next record (".pcdPK"), so no word boundaries here.
    const names = utf8.decode(cd);
    if (/\.(db3|mcap|bag)/i.test(names)) return false;
    if (/\.(pcd|ply|las)/i.test(names)) return true;
  }
  return false;
}
