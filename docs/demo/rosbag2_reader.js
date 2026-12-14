// Reads a ROS 2 bag (rosbag2) in the browser, with no library: a .zip of the bag directory, or its
// .db3 (SQLite) or .mcap storage file. Used by slam_worker.js; also loads in Node.js
// (web/rosbag2_reader_check.js) with a file-backed source.
//
// A source is { size, readAt(offset, length) -> Uint8Array } and is read synchronously (in the
// worker: FileReaderSync on the File, or an OPFS sync access handle for a deflated zip entry).
//
//   const bag = Rosbag2.openStorage(source, name);         // .db3 or .mcap
//   bag.topics            -> [{ id, name, type, count? }]
//   bag.messages(topicIds) -> iterator of { topicId, timestamp (ns, Number), data (Uint8Array CDR),
//                             encoding ('ros1' for a ROS 1 .bag, read by ros1_bag.js) }
//   Rosbag2.decodeImu(data, encoding), Rosbag2.decodePointCloud2(data, encoding),
//   Rosbag2.decodeCloud(type, data, encoding)
/* exported Rosbag2 */
'use strict';

const Rosbag2 = (() => {
  const utf8 = new TextDecoder();

  // ---------------------------------------------------------------- zip (central directory) ---
  // Entries of a zip file: [{ name, method (0 stored, 8 deflate), compressedSize, size, dataOffset }].
  function zipEntries(source) {
    const tailLength = Math.min(source.size, 65536 + 22);
    const tail = source.readAt(source.size - tailLength, tailLength);
    const tv = new DataView(tail.buffer, tail.byteOffset, tail.byteLength);
    let eocd = -1;
    for (let i = tail.length - 22; i >= 0; i--) {
      if (tv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
    }
    if (eocd < 0) throw new Error('not a zip file (no end of central directory)');
    let count = tv.getUint16(eocd + 10, true);
    let cdSize = tv.getUint32(eocd + 12, true);
    let cdOffset = tv.getUint32(eocd + 16, true);
    if (count === 0xffff || cdOffset === 0xffffffff) {
      // ZIP64: the locator sits just before the end record.
      const loc = eocd - 20;
      if (loc < 0 || tv.getUint32(loc, true) !== 0x07064b50) throw new Error('bad ZIP64 locator');
      const recordOffset = Number(tv.getBigUint64(loc + 8, true));
      const rec = source.readAt(recordOffset, 56);
      const rv = new DataView(rec.buffer, rec.byteOffset, rec.byteLength);
      if (rv.getUint32(0, true) !== 0x06064b50) throw new Error('bad ZIP64 end record');
      count = Number(rv.getBigUint64(32, true));
      cdSize = Number(rv.getBigUint64(40, true));
      cdOffset = Number(rv.getBigUint64(48, true));
    }
    const cd = source.readAt(cdOffset, cdSize);
    const cv = new DataView(cd.buffer, cd.byteOffset, cd.byteLength);
    const entries = [];
    let p = 0;
    for (let k = 0; k < count; k++) {
      if (cv.getUint32(p, true) !== 0x02014b50) throw new Error('bad zip central directory');
      const method = cv.getUint16(p + 10, true);
      let compressedSize = cv.getUint32(p + 20, true);
      let size = cv.getUint32(p + 24, true);
      const nameLen = cv.getUint16(p + 28, true);
      const extraLen = cv.getUint16(p + 30, true);
      const commentLen = cv.getUint16(p + 32, true);
      let localOffset = cv.getUint32(p + 42, true);
      const name = utf8.decode(cd.subarray(p + 46, p + 46 + nameLen));
      // ZIP64 extra field: the 0xffffffff values follow in the order size, compressed, offset.
      let e = p + 46 + nameLen;
      const extraEnd = e + extraLen;
      while (e + 4 <= extraEnd) {
        const id = cv.getUint16(e, true);
        const len = cv.getUint16(e + 2, true);
        if (id === 0x0001) {
          let q = e + 4;
          if (size === 0xffffffff) { size = Number(cv.getBigUint64(q, true)); q += 8; }
          if (compressedSize === 0xffffffff) { compressedSize = Number(cv.getBigUint64(q, true)); q += 8; }
          if (localOffset === 0xffffffff) { localOffset = Number(cv.getBigUint64(q, true)); }
        }
        e += 4 + len;
      }
      p = extraEnd + commentLen;
      if (name.endsWith('/') || name.startsWith('__MACOSX/') || name.split('/').pop().startsWith('._')) continue;
      const local = source.readAt(localOffset, 30);
      const lv = new DataView(local.buffer, local.byteOffset, local.byteLength);
      if (lv.getUint32(0, true) !== 0x04034b50) throw new Error(`bad zip local header for ${name}`);
      const dataOffset = localOffset + 30 + lv.getUint16(26, true) + lv.getUint16(28, true);
      entries.push({ name, method, compressedSize, size, dataOffset });
    }
    return entries;
  }

  // A stored zip entry as a source.
  function storedEntrySource(source, entry) {
    return {
      size: entry.size,
      readAt: (offset, length) => source.readAt(entry.dataOffset + offset, length),
    };
  }

  // ------------------------------------------------------------------------------- SQLite ---
  // The rosbag2 sqlite3 storage: tables topics(id, name, type, ...) and
  // messages(id, topic_id, timestamp, data), read from their b-trees.
  function openSqlite(source) {
    const header = source.readAt(0, 100);
    if (utf8.decode(header.subarray(0, 15)) !== 'SQLite format 3') throw new Error('not an SQLite file');
    let pageSize = (header[16] << 8) | header[17];
    if (pageSize === 1) pageSize = 65536;
    const usable = pageSize - header[20];
    const pageCache = new Map();
    const page = (n) => {
      let p = pageCache.get(n);
      if (!p) {
        p = source.readAt((n - 1) * pageSize, pageSize);
        if (pageCache.size > 4096) pageCache.clear();
        pageCache.set(n, p);
      }
      return p;
    };
    const varint = (b, pos) => {  // -> [value (Number), next position]
      let value = 0;
      for (let i = 0; i < 8; i++) {
        const byte = b[pos + i];
        value = value * 128 + (byte & 0x7f);
        if (!(byte & 0x80)) return [value, pos + i + 1];
      }
      return [value * 256 + b[pos + 8], pos + 9];
    };
    // Calls visit(rowid, cellPage, payloadPos, payloadSize) for every row, in rowid order.
    const walk = (root, visit) => {
      const stack = [root];
      while (stack.length) {
        const n = stack.pop();
        const b = page(n);
        const h = n === 1 ? 100 : 0;
        const type = b[h];
        const cells = (b[h + 3] << 8) | b[h + 4];
        if (type === 0x05) {  // interior table page: children in key order, then the right-most
          const children = [];
          for (let i = 0; i < cells; i++) {
            const c = (b[h + 12 + 2 * i] << 8) | b[h + 13 + 2 * i];
            children.push(((b[c] << 24) >>> 0) + (b[c + 1] << 16) + (b[c + 2] << 8) + b[c + 3]);
          }
          children.push(((b[h + 8] << 24) >>> 0) + (b[h + 9] << 16) + (b[h + 10] << 8) + b[h + 11]);
          for (let i = children.length - 1; i >= 0; i--) stack.push(children[i]);
        } else if (type === 0x0d) {  // leaf table page
          for (let i = 0; i < cells; i++) {
            let c = (b[h + 8 + 2 * i] << 8) | b[h + 9 + 2 * i];
            let payloadSize;
            let rowid;
            [payloadSize, c] = varint(b, c);
            [rowid, c] = varint(b, c);
            visit(rowid, b, c, payloadSize);
          }
        } else {
          throw new Error(`unexpected SQLite b-tree page type ${type} on page ${n}`);
        }
      }
    };
    // The payload of a cell (with its overflow pages), or its first `limit` bytes.
    const payload = (b, pos, size, limit = Infinity) => {
      const maxLocal = usable - 35;
      let local = size;
      if (size > maxLocal) {
        const minLocal = Math.floor(((usable - 12) * 32) / 255) - 23;
        const k = minLocal + ((size - minLocal) % (usable - 4));
        local = k <= maxLocal ? k : minLocal;
      }
      const want = Math.min(size, limit);
      if (want <= local) return b.subarray(pos, pos + want);
      const out = new Uint8Array(want);
      out.set(b.subarray(pos, pos + local));
      let filled = local;
      let next = ((b[pos + local] << 24) >>> 0) + (b[pos + local + 1] << 16) + (b[pos + local + 2] << 8) + b[pos + local + 3];
      while (filled < want && next) {
        const o = page(next);
        const take = Math.min(usable - 4, want - filled);
        out.set(o.subarray(4, 4 + take), filled);
        filled += take;
        next = ((o[0] << 24) >>> 0) + (o[1] << 16) + (o[2] << 8) + o[3];
      }
      return out;
    };
    // Decodes a record's columns; blobs and texts longer than `blobLimit` are returned as
    // { offset, length } within the payload instead of their bytes.
    const record = (bytes, blobLimit = Infinity) => {
      let [headerSize, pos] = varint(bytes, 0);
      const types = [];
      while (pos < headerSize) {
        let t;
        [t, pos] = varint(bytes, pos);
        types.push(t);
      }
      const values = [];
      let off = headerSize;
      const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
      for (const t of types) {
        if (t === 0) values.push(null);
        else if (t >= 1 && t <= 6) {
          const len = [0, 1, 2, 3, 4, 6, 8][t];
          let v = 0;
          if (off + len <= bytes.length) {
            const negative = bytes[off] & 0x80;
            for (let i = 0; i < len; i++) v = v * 256 + bytes[off + i];
            if (negative) v -= 2 ** (8 * len);
          }
          values.push(v);
          off += len;
        } else if (t === 7) { values.push(off + 8 <= bytes.length ? dv.getFloat64(off) : NaN); off += 8; }
        else if (t === 8) values.push(0);
        else if (t === 9) values.push(1);
        else if (t >= 12) {
          const len = t % 2 === 0 ? (t - 12) / 2 : (t - 13) / 2;
          if (len > blobLimit || off + len > bytes.length) values.push({ offset: off, length: len });
          else values.push(t % 2 === 0 ? bytes.slice(off, off + len) : utf8.decode(bytes.subarray(off, off + len)));
          off += len;
        } else values.push(null);
      }
      return values;
    };
    const columnsOf = (sql) => {
      const body = sql.slice(sql.indexOf('(') + 1, sql.lastIndexOf(')'));
      return body.split(',').map((c) => c.trim().split(/\s+/)[0].replace(/["`[\]]/g, '').toLowerCase());
    };

    const tables = {};
    walk(1, (rowid, b, pos, size) => {
      const [type, name, , rootpage, sql] = record(payload(b, pos, size));
      if (type === 'table') tables[name] = { root: rootpage, columns: columnsOf(sql || '') };
    });
    if (!tables.topics || !tables.messages) throw new Error('no rosbag2 topics/messages tables in this SQLite file');
    const tc = tables.topics.columns;
    const topics = [];
    walk(tables.topics.root, (rowid, b, pos, size) => {
      const v = record(payload(b, pos, size));
      const col = (name) => v[tc.indexOf(name)];
      topics.push({ id: col('id') === null ? rowid : col('id'), name: col('name'), type: col('type') });
    });
    const mc = tables.messages.columns;
    const topicCol = mc.indexOf('topic_id');
    const stampCol = mc.indexOf('timestamp');
    const dataCol = mc.indexOf('data');
    // Message counts per topic from the leaf pages alone (the blobs' overflow pages are not read).
    const counts = new Map();
    walk(tables.messages.root, (rowid, b, pos, size) => {
      const id = record(payload(b, pos, size, 64), 0)[topicCol];
      counts.set(id, (counts.get(id) || 0) + 1);
    });
    for (const t of topics) t.count = counts.get(t.id) || 0;
    return {
      format: 'sqlite3',
      topics,
      * messages(topicIds) {
        const wanted = new Set(topicIds);
        const rows = [];
        // Collected per leaf page so the generator can yield between pages.
        const stack = [tables.messages.root];
        while (stack.length) {
          const n = stack.pop();
          const b = page(n);
          const h = n === 1 ? 100 : 0;
          if (b[h] === 0x05) {
            const cells = (b[h + 3] << 8) | b[h + 4];
            const children = [];
            for (let i = 0; i < cells; i++) {
              const c = (b[h + 12 + 2 * i] << 8) | b[h + 13 + 2 * i];
              children.push(((b[c] << 24) >>> 0) + (b[c + 1] << 16) + (b[c + 2] << 8) + b[c + 3]);
            }
            children.push(((b[h + 8] << 24) >>> 0) + (b[h + 9] << 16) + (b[h + 10] << 8) + b[h + 11]);
            for (let i = children.length - 1; i >= 0; i--) stack.push(children[i]);
            continue;
          }
          if (b[h] !== 0x0d) throw new Error(`unexpected SQLite page type ${b[h]}`);
          const cells = (b[h + 3] << 8) | b[h + 4];
          rows.length = 0;
          for (let i = 0; i < cells; i++) {
            let c = (b[h + 8 + 2 * i] << 8) | b[h + 9 + 2 * i];
            let size;
            [size, c] = varint(b, c);
            [, c] = varint(b, c);
            // The columns before the blob fit in the first bytes of the payload.
            const head = record(payload(b, c, size, 64), 0);
            if (!wanted.has(head[topicCol])) continue;
            const full = payload(b, c, size);
            const values = record(full, 0);
            const blob = values[dataCol];
            rows.push({ topicId: head[topicCol], timestamp: head[stampCol], data: full.subarray(blob.offset, blob.offset + blob.length) });
          }
          for (const row of rows) yield row;
        }
      },
    };
  }

  // --------------------------------------------------------------------------------- MCAP ---
  // Records in file order; chunks are uncompressed or zstd (with a zstd decoder passed in as
  // options.zstd(Uint8Array, size) -> Uint8Array, e.g. fzstd's decompress).
  function openMcap(source, options = {}) {
    const magic = source.readAt(0, 8);
    if (magic[0] !== 0x89 || utf8.decode(magic.subarray(1, 5)) !== 'MCAP') throw new Error('not an MCAP file');
    const u64 = (dv, p) => Number(dv.getBigUint64(p, true));
    const str = (b, dv, p) => { const n = dv.getUint32(p, true); return [utf8.decode(b.subarray(p + 4, p + 4 + n)), p + 4 + n]; };
    const schemas = new Map();
    const channels = new Map();
    const parseRecord = (op, b, onMessage) => {
      const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
      if (op === 0x03) {  // Schema
        const id = dv.getUint16(0, true);
        const [name] = str(b, dv, 2);
        schemas.set(id, name);
      } else if (op === 0x04) {  // Channel
        const id = dv.getUint16(0, true);
        const schemaId = dv.getUint16(2, true);
        const [topic] = str(b, dv, 4);
        if (!channels.has(id)) channels.set(id, { id, name: topic, schemaId });
      } else if (op === 0x05 && onMessage) {  // Message
        onMessage(dv.getUint16(0, true), u64(dv, 6), b.subarray(22));
      }
    };
    // Calls each(op, bytes) for the top-level records, reading the file in pieces.
    const scan = function* (onMessage) {
      let off = 8;
      while (off + 9 <= source.size) {
        const head = source.readAt(off, 9);
        const hv = new DataView(head.buffer, head.byteOffset, 9);
        const op = head[0];
        const len = u64(hv, 1);
        off += 9;
        if (op === 0x02) break;  // Footer
        if (op === 0x06 || op === 0x03 || op === 0x04 || (op === 0x05 && onMessage)) {
          const b = source.readAt(off, len);
          if (op === 0x06) {  // Chunk
            const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
            const uncompressed = u64(dv, 16);
            let p = 28;
            const [compression, q] = str(b, dv, p);
            p = q;
            const recordsLen = u64(dv, p);
            let records = b.subarray(p + 8, p + 8 + recordsLen);
            if (compression === 'zstd') {
              if (!options.zstd) throw new Error('this MCAP file has zstd-compressed chunks and no zstd decoder is loaded');
              records = options.zstd(records, uncompressed);
            } else if (compression !== '') {
              throw new Error(`MCAP chunk compression "${compression}" is not supported (use none or zstd)`);
            }
            const rv = new DataView(records.buffer, records.byteOffset, records.byteLength);
            let r = 0;
            const batch = [];
            while (r + 9 <= records.length) {
              const rop = records[r];
              const rlen = u64(rv, r + 1);
              parseRecord(rop, records.subarray(r + 9, r + 9 + rlen), onMessage && ((c, t, d) => batch.push([c, t, d])));
              r += 9 + rlen;
            }
            for (const m of batch) yield m;
          } else {
            const batch = [];
            parseRecord(op, b, onMessage && ((c, t, d) => batch.push([c, t, d])));
            for (const m of batch) yield m;
          }
        }
        off += len;
      }
    };
    // Topics and message counts from the summary section (Schema, Channel and Statistics records
    // after the data), found through the footer; a file without one is scanned instead.
    const counts = new Map();
    let haveSummary = false;
    if (source.size >= 8 + 9 + 20 + 8) {
      const foot = source.readAt(source.size - 8 - 20 - 9, 9 + 20);
      const fv = new DataView(foot.buffer, foot.byteOffset, foot.byteLength);
      const summaryStart = foot[0] === 0x02 ? u64(fv, 9) : 0;
      const summaryOffsetStart = foot[0] === 0x02 ? u64(fv, 17) : 0;
      if (summaryStart > 0) {
        const end = summaryOffsetStart > 0 ? summaryOffsetStart : source.size - 8 - 20 - 9;
        const sb = source.readAt(summaryStart, end - summaryStart);
        const sv = new DataView(sb.buffer, sb.byteOffset, sb.byteLength);
        let r = 0;
        while (r + 9 <= sb.length) {
          const op = sb[r];
          const len = u64(sv, r + 1);
          const body = sb.subarray(r + 9, r + 9 + len);
          if (op === 0x0b) {  // Statistics: per-channel message counts
            const bv = new DataView(body.buffer, body.byteOffset, body.byteLength);
            let q = 8 + 2 + 4 + 4 + 4 + 4 + 8 + 8;
            const mapLen = bv.getUint32(q, true);
            q += 4;
            for (const stop = q + mapLen; q + 10 <= stop; q += 10) counts.set(bv.getUint16(q, true), u64(bv, q + 2));
          } else {
            parseRecord(op, body, null);
          }
          r += 9 + len;
        }
        haveSummary = channels.size > 0;
      }
    }
    if (!haveSummary) {
      for (const unused of scan(null)) { void unused; }
    }
    const topics = [...channels.values()].map((c) => ({
      id: c.id, name: c.name, type: schemas.get(c.schemaId) || '',
      count: counts.has(c.id) ? counts.get(c.id) : undefined,
    }));
    return {
      format: 'mcap',
      topics,
      * messages(topicIds) {
        const wanted = new Set(topicIds);
        for (const [channel, logTime, data] of scan(() => {})) {
          if (wanted.has(channel)) yield { topicId: channel, timestamp: logTime, data };
        }
      },
    };
  }

  function openStorage(source, name, options) {
    const head = source.readAt(0, 16);
    if (utf8.decode(head.subarray(0, 15)) === 'SQLite format 3') return openSqlite(source);
    if (head[0] === 0x89 && utf8.decode(head.subarray(1, 5)) === 'MCAP') return openMcap(source, options);
    const ros1 = typeof Ros1Bag !== 'undefined' ? Ros1Bag : (typeof require === 'function' ? require('./ros1_bag.js') : null);
    if (ros1 && ros1.isBag(source)) return ros1.open(source);
    throw new Error(`${name}: not a rosbag2 storage file (.db3 or .mcap) or a ROS 1 .bag`);
  }

  // ---------------------------------------------------------------------------------- CDR ---
  class Cdr {
    constructor(data) {
      this.b = data;
      this.dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
      this.little = data[1] === 1 || data[1] === 3;  // CDR_LE / PL_CDR_LE
      this.p = 4;
    }
    align(n) { const r = (this.p - 4) % n; if (r) this.p += n - r; }
    u8() { return this.b[this.p++]; }
    i8() { const v = this.b[this.p++]; return v > 127 ? v - 256 : v; }
    u16() { this.align(2); const v = this.dv.getUint16(this.p, this.little); this.p += 2; return v; }
    u32() { this.align(4); const v = this.dv.getUint32(this.p, this.little); this.p += 4; return v; }
    i32() { this.align(4); const v = this.dv.getInt32(this.p, this.little); this.p += 4; return v; }
    f64() { this.align(8); const v = this.dv.getFloat64(this.p, this.little); this.p += 8; return v; }
    string() { const n = this.u32(); const s = utf8.decode(this.b.subarray(this.p, this.p + Math.max(0, n - 1))); this.p += n; return s; }
    header() { return { sec: this.i32(), nsec: this.u32(), frameId: this.string() }; }
  }
  // The ROS 1 serialization (ros1_bag.js marks its messages encoding 'ros1'): little-endian, packed
  // (no alignment), a header with a seq field first, strings without a terminator.
  class Ros1 extends Cdr {
    constructor(data) {
      super(data);
      this.little = true;
      this.p = 0;
    }
    align() {}
    string() { const n = this.u32(); const s = utf8.decode(this.b.subarray(this.p, this.p + n)); this.p += n; return s; }
    header() { this.u32(); return { sec: this.u32(), nsec: this.u32(), frameId: this.string() }; }
  }
  const reader = (data, encoding) => (encoding === 'ros1' ? new Ros1(data) : new Cdr(data));

  // sensor_msgs/msg/Imu -> { sec, nsec, frameId, values: [ax, ay, az, wx, wy, wz] }
  function decodeImu(data, encoding) {
    const c = reader(data, encoding);
    const h = c.header();
    for (let i = 0; i < 4 + 9; i++) c.f64();  // orientation, its covariance
    const w = [c.f64(), c.f64(), c.f64()];
    for (let i = 0; i < 9; i++) c.f64();
    const a = [c.f64(), c.f64(), c.f64()];
    return { ...h, values: [a[0], a[1], a[2], w[0], w[1], w[2]] };
  }

  // std_msgs/msg/String -> its text (e.g. the Ouster driver's metadata JSON).
  function decodeString(data, encoding) {
    return reader(data, encoding).string();
  }

  // sensor_msgs/msg/NavSatFix -> { sec, nsec, frameId, status (-1 no fix, 0 fix, 1 SBAS,
  // 2 GBAS/RTK), service, latitude, longitude, altitude, covariance (9), covarianceType }
  function decodeNavSatFix(data, encoding) {
    const c = reader(data, encoding);
    const h = c.header();
    const status = c.i8();
    const service = c.u16();
    const latitude = c.f64();
    const longitude = c.f64();
    const altitude = c.f64();
    const covariance = [];
    for (let i = 0; i < 9; i++) covariance.push(c.f64());
    const covarianceType = c.u8();
    return { ...h, status, service, latitude, longitude, altitude, covariance, covarianceType };
  }

  // sensor_msgs/msg/PointCloud2 -> { sec, nsec, frameId, height, width, fields, isBigEndian,
  // pointStep, rowStep, data (Uint8Array view) }
  function decodePointCloud2(data, encoding) {
    const c = reader(data, encoding);
    const h = c.header();
    const height = c.u32();
    const width = c.u32();
    const nFields = c.u32();
    const fields = [];
    for (let i = 0; i < nFields; i++) {
      const name = c.string();
      const offset = c.u32();
      const datatype = c.u8();
      const count = c.u32();
      fields.push({ name, offset, datatype, count });
    }
    const isBigEndian = c.u8() !== 0;
    const pointStep = c.u32();
    const rowStep = c.u32();
    const n = c.u32();
    const bytes = c.b.subarray(c.p, c.p + n);
    return { ...h, height, width, fields, isBigEndian, pointStep, rowStep, data: bytes };
  }

  // Reads in 4 MB blocks, keeping the last few: the SQLite reader asks for one 4 KB page at a time,
  // and every synchronous File or OPFS read costs far more than copying from memory (a 1.4 GB bag
  // was read in minutes page by page, in seconds by blocks). Blocks are never reused, so the views
  // handed out stay valid.
  function blockCache(source, blockSize = 4 << 20, keep = 8) {
    const blocks = new Map();
    const block = (i) => {
      let b = blocks.get(i);
      if (b) {
        blocks.delete(i);
      } else {
        const start = i * blockSize;
        b = source.readAt(start, Math.min(blockSize, source.size - start));
        if (blocks.size >= keep) blocks.delete(blocks.keys().next().value);
      }
      blocks.set(i, b);  // most recently used last
      return b;
    };
    return {
      size: source.size,
      readAt(offset, length) {
        if (length > blockSize) return source.readAt(offset, length);
        const first = Math.floor(offset / blockSize);
        const last = Math.floor((offset + length - 1) / blockSize);
        const at = offset - first * blockSize;
        if (first === last || length === 0) return block(first).subarray(at, at + length);
        const out = new Uint8Array(length);
        const head = block(first).subarray(at);
        out.set(head, 0);
        out.set(block(last).subarray(0, length - head.length), head.length);
        return out;
      },
    };
  }

  // livox_ros_driver2/msg/CustomMsg (and livox_ros_driver's): the Livox driver's own point format
  // (xfer_format 1), read as a PointCloud2 without copying. In CDR every CustomPoint (uint32
  // offset_time, float32 x y z, uint8 reflectivity tag line) is 19 bytes padded to 20, so the
  // points are a regular array: point_step 20 with these fields. offset_time is nanoseconds from
  // the header stamp, which RKO-LIO's driver reads as the Livox ROS driver writes it; the
  // reflectivity becomes "intensity" as scripts/convert_geode_bag.py converts it.
  const LIVOX_FIELDS = [
    { name: 'offset_time', offset: 0, datatype: 6, count: 1 },
    { name: 'x', offset: 4, datatype: 7, count: 1 },
    { name: 'y', offset: 8, datatype: 7, count: 1 },
    { name: 'z', offset: 12, datatype: 7, count: 1 },
    { name: 'intensity', offset: 16, datatype: 2, count: 1 },
    { name: 'tag', offset: 17, datatype: 2, count: 1 },
    { name: 'line', offset: 18, datatype: 2, count: 1 },
  ];
  const LIVOX_TYPES = ['livox_ros_driver2/msg/CustomMsg', 'livox_ros_driver/msg/CustomMsg'];
  function decodeLivoxCustomMsg(data, encoding) {
    const c = reader(data, encoding);
    const h = c.header();
    c.align(8);
    const timebaseLo = c.u32();  // uint64 timebase (the scan start in ns), not needed: header.stamp
    const timebaseHi = c.u32();
    const pointNum = c.u32();
    c.p += 1 + 3;  // lidar_id, rsvd[3]
    const n = c.u32();
    c.align(4);
    // CDR pads each point to 20 bytes; ROS 1 packs them in 19.
    const step = encoding === 'ros1' ? 19 : 20;
    let bytes = c.b.subarray(c.p, c.p + n * step);
    if (bytes.length < n * step) {  // the last point has no padding byte
      const full = new Uint8Array(n * step);
      full.set(bytes);
      bytes = full;
    }
    return {
      ...h, height: 1, width: n, fields: LIVOX_FIELDS, isBigEndian: !c.little, pointStep: step, rowStep: n * step,
      data: bytes, livox: { timebase: timebaseHi * 4294967296 + timebaseLo, pointNum },
    };
  }

  // velodyne_msgs/msg/VelodyneScan: raw packets, which the odometry module decodes
  // (web/velodyne_web.cpp, velodyne_pointcloud's decoder) into x y z intensity ring time. Here: the
  // header, the packets packed as n x (int32 sec, uint32 nsec, uint8[1206]) for that decoder, and
  // the product id byte of the first packet (0x22 VLP-16, 0x28 VLP-32C, 0x21 HDL-32E, 0xA1 VLS-128).
  const VELODYNE_TYPE = 'velodyne_msgs/msg/VelodyneScan';
  const VELODYNE_FIELDS = [
    { name: 'x', offset: 0, datatype: 7, count: 1 }, { name: 'y', offset: 4, datatype: 7, count: 1 },
    { name: 'z', offset: 8, datatype: 7, count: 1 }, { name: 'intensity', offset: 12, datatype: 7, count: 1 },
    { name: 'ring', offset: 16, datatype: 4, count: 1 }, { name: 'time', offset: 18, datatype: 7, count: 1 },
  ];
  const VELODYNE_PRODUCTS = { 0x22: 'VLP16', 0x28: '32C', 0x21: '32E', 0xa1: 'VLS128' };
  function decodeVelodyneScan(data, encoding) {
    const c = reader(data, encoding);
    const h = c.header();
    const n = c.u32();
    const packets = new Uint8Array(n * 1214);
    const out = new DataView(packets.buffer);
    for (let i = 0; i < n; i++) {
      out.setUint32(i * 1214, c.u32(), true);  // stamp sec (int32 bits), CDR-aligned
      out.setUint32(i * 1214 + 4, c.u32(), true);
      packets.set(c.b.subarray(c.p, c.p + 1206), i * 1214 + 8);
      c.p += 1206;
    }
    const product = n ? packets[8 + 1205] : 0;
    return {
      ...h, height: 1, width: n * 384, fields: VELODYNE_FIELDS, isBigEndian: false, pointStep: 22, rowStep: 0,
      data: new Uint8Array(0), velodyne: { count: n, packets, product, model: VELODYNE_PRODUCTS[product] || null },
    };
  }

  const CLOUD_TYPES = ['sensor_msgs/msg/PointCloud2', ...LIVOX_TYPES, VELODYNE_TYPE];
  // A LiDAR message of any CLOUD_TYPES as a PointCloud2 (a VelodyneScan: its packets, to decode).
  function decodeCloud(type, data, encoding) {
    if (type === VELODYNE_TYPE) return decodeVelodyneScan(data, encoding);
    return LIVOX_TYPES.includes(type) ? decodeLivoxCustomMsg(data, encoding) : decodePointCloud2(data, encoding);
  }

  return { CLOUD_TYPES, LIVOX_TYPES, VELODYNE_TYPE, decodeVelodyneScan, decodeCloud, decodeString, decodeLivoxCustomMsg, blockCache, zipEntries, storedEntrySource, openStorage, openSqlite, openMcap, decodeImu, decodeNavSatFix, decodePointCloud2 };
})();

if (typeof module !== 'undefined') module.exports = Rosbag2;
