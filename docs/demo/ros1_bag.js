// Reads a ROS 1 bag (format 2.0: rosbag record's .bag) in the browser, with no library, as
// rosbag2_reader.js reads a ROS 2 bag: the same { format, topics, messages(ids) } interface, with
// the topic types in ROS 2 spelling (sensor_msgs/Imu -> sensor_msgs/msg/Imu) and every message
// marked encoding 'ros1' so Rosbag2's decoders read the ROS 1 serialization (no CDR alignment, a
// header seq field, strings without a terminator).
//
// The bag's index (connection and chunk-info records after index_pos) gives the topics and their
// message counts; messages are read chunk by chunk, each chunk uncompressed ('none'), LZ4 (roslz4:
// the LZ4 frame format) or bzip2, both decoded here.
//
//   Ros1Bag.isBag(source)  -> true for '#ROSBAG V2.0'
//   Ros1Bag.open(source)   -> { format: 'ros1', topics, messages(topicIds) }
//   Ros1Bag.lz4Frame(bytes, size), Ros1Bag.bunzip2(bytes, size)   (exported for the checks)
/* exported Ros1Bag */
'use strict';

const Ros1Bag = (() => {
  const utf8 = new TextDecoder();
  const MAGIC = '#ROSBAG V2.0\n';
  const OP_MESSAGE = 0x02;
  const OP_BAG_HEADER = 0x03;
  const OP_CHUNK = 0x05;
  const OP_CONNECTION = 0x07;
  const OP_CHUNK_INFO = 0x06;

  const isBag = (source) => source.size >= 13 && utf8.decode(source.readAt(0, 13)) === MAGIC;
  const u32 = (b, o = 0) => (b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)) >>> 0;
  const u64 = (b, o = 0) => u32(b, o) + u32(b, o + 4) * 4294967296;

  // The fields of a record header: name=value, each prefixed by its length.
  function headerFields(bytes) {
    const fields = {};
    for (let p = 0; p + 4 <= bytes.length;) {
      const len = u32(bytes, p);
      const field = bytes.subarray(p + 4, p + 4 + len);
      const eq = field.indexOf(0x3d);
      fields[utf8.decode(field.subarray(0, eq))] = field.subarray(eq + 1);
      p += 4 + len;
    }
    return fields;
  }
  // A record at `at` of a byte array: { fields, data, next }.
  function recordIn(bytes, at) {
    const headerLen = u32(bytes, at);
    const fields = headerFields(bytes.subarray(at + 4, at + 4 + headerLen));
    const dataLen = u32(bytes, at + 4 + headerLen);
    const start = at + 8 + headerLen;
    return { fields, data: bytes.subarray(start, start + dataLen), next: start + dataLen };
  }
  // A record at `at` of the source (header and data read separately).
  function recordAt(source, at) {
    const headerLen = u32(source.readAt(at, 4));
    const fields = headerFields(source.readAt(at + 4, headerLen));
    const dataLen = u32(source.readAt(at + 4 + headerLen, 4));
    const start = at + 8 + headerLen;
    return { fields, dataOffset: start, dataLen, next: start + dataLen };
  }
  const ros2Type = (type) => (type.includes('/msg/') ? type : type.replace('/', '/msg/'));

  function open(source) {
    if (!isBag(source)) throw new Error('not a ROS 1 bag (format 2.0)');
    const bagHeader = recordAt(source, 13);
    if (bagHeader.fields.op[0] !== OP_BAG_HEADER) throw new Error('ROS 1 bag: no bag header record');
    const indexPos = u64(bagHeader.fields.index_pos);
    if (!indexPos) throw new Error('this ROS 1 bag has no index (its recording was interrupted); run `rosbag reindex` on it first');
    const index = source.readAt(indexPos, source.size - indexPos);
    const connections = new Map();  // conn -> { topic, type }
    const chunks = [];
    for (let at = 0; at + 8 <= index.length;) {
      const r = recordIn(index, at);
      const op = r.fields.op && r.fields.op[0];
      if (op === OP_CONNECTION) {
        const c = headerFields(r.data);
        connections.set(u32(r.fields.conn), { topic: utf8.decode(r.fields.topic), type: ros2Type(utf8.decode(c.type)) });
      } else if (op === OP_CHUNK_INFO) {
        const counts = new Map();
        for (let i = 0; i + 8 <= r.data.length; i += 8) counts.set(u32(r.data, i), u32(r.data, i + 4));
        chunks.push({ pos: u64(r.fields.chunk_pos), start: u64(r.fields.start_time), counts });
      }
      at = r.next;
    }
    chunks.sort((a, b) => a.pos - b.pos);
    // One topic per name (a topic recorded from several publishers has several connections).
    const topics = [];
    const topicOf = new Map();  // conn -> topic id
    for (const [conn, c] of [...connections].sort((a, b) => a[0] - b[0])) {
      let t = topics.find((x) => x.name === c.topic);
      if (!t) { t = { id: topics.length + 1, name: c.topic, type: c.type, count: 0 }; topics.push(t); }
      topicOf.set(conn, t.id);
    }
    for (const chunk of chunks) for (const [conn, n] of chunk.counts) if (topicOf.has(conn)) topics[topicOf.get(conn) - 1].count += n;

    return {
      format: 'ros1',
      topics,
      * messages(topicIds) {
        const wanted = new Set(topicIds);
        for (const chunk of chunks) {
          if (![...chunk.counts.keys()].some((conn) => wanted.has(topicOf.get(conn)))) continue;
          const record = recordAt(source, chunk.pos);
          if (record.fields.op[0] !== OP_CHUNK) throw new Error(`ROS 1 bag: no chunk at ${chunk.pos}`);
          const compression = utf8.decode(record.fields.compression);
          const size = u32(record.fields.size);
          const raw = source.readAt(record.dataOffset, record.dataLen);
          const data = compression === 'none' ? raw : compression === 'lz4' ? lz4Frame(raw, size) :
            compression === 'bz2' ? bunzip2(raw, size) : null;
          if (!data) throw new Error(`ROS 1 bag: chunk compression "${compression}" is not supported`);
          for (let at = 0; at + 8 <= data.length;) {
            const r = recordIn(data, at);
            if (r.fields.op[0] === OP_MESSAGE) {
              const id = topicOf.get(u32(r.fields.conn));
              if (wanted.has(id)) {
                const time = r.fields.time;
                yield { topicId: id, timestamp: u32(time) * 1e9 + u32(time, 4), data: r.data, encoding: 'ros1' };
              }
            }
            at = r.next;
          }
        }
      },
    };
  }

  // ------------------------------------------------------------------------------------ LZ4 ---
  // The LZ4 frame format (what roslz4 writes): blocks of LZ4 sequences, possibly linked (matches
  // reaching into earlier blocks), decoded into one buffer of the chunk's uncompressed size.
  function lz4Frame(src, size) {
    if (u32(src, 0) !== 0x184d2204) throw new Error('ROS 1 bag: bad LZ4 frame');
    const flg = src[4];
    let p = 6 + ((flg & 0x08) ? 8 : 0) + ((flg & 0x01) ? 4 : 0) + 1;  // FLG BD [size] [dict] HC
    const blockChecksum = (flg & 0x10) !== 0;
    const out = new Uint8Array(size);
    let o = 0;
    for (;;) {
      const word = u32(src, p);
      p += 4;
      if (word === 0) break;
      const len = word & 0x7fffffff;
      if (word & 0x80000000) {
        out.set(src.subarray(p, p + len), o);
        o += len;
      } else {
        o = lz4Block(src, p, p + len, out, o);
      }
      p += len + (blockChecksum ? 4 : 0);
    }
    if (o !== size) throw new Error(`ROS 1 bag: LZ4 chunk is ${o} bytes, expected ${size}`);
    return out;
  }
  function lz4Block(src, p, end, out, o) {
    while (p < end) {
      const token = src[p++];
      let literals = token >> 4;
      if (literals === 15) { let b; do { b = src[p++]; literals += b; } while (b === 255); }
      out.set(src.subarray(p, p + literals), o);
      o += literals;
      p += literals;
      if (p >= end) break;
      const offset = src[p] | (src[p + 1] << 8);
      p += 2;
      let match = (token & 15) + 4;
      if ((token & 15) === 15) { let b; do { b = src[p++]; match += b; } while (b === 255); }
      for (let m = o - offset, k = 0; k < match; k++) out[o++] = out[m + k];
    }
    return o;
  }

  // ---------------------------------------------------------------------------------- bzip2 ---
  // A bzip2 stream (or several concatenated): per block, Huffman-coded MTF/RLE2 symbols, the
  // inverse Burrows-Wheeler transform, then the initial run-length decoding.
  function bunzip2(src, size) {
    const out = new Uint8Array(size);
    let o = 0;
    // A buffered bit reader: `held` bits of `buf` are unread (most significant first).
    let byte = 0, buf = 0, held = 0;
    const bits = (n) => {
      while (held < n) { buf = ((buf << 8) | (byte < src.length ? src[byte] : 0)) >>> 0; byte++; held += 8; }
      held -= n;
      return (buf >>> held) & ((1 << n) - 1);  // n <= 24
    };
    const bit = () => {
      if (held === 0) { buf = byte < src.length ? src[byte] : 0; byte++; held = 8; }
      held--;
      return (buf >>> held) & 1;
    };
    const alignByte = () => { held -= held & 7; };
    while (byte - (held >> 3) + 4 <= src.length) {
      if (bits(8) !== 0x42 || bits(8) !== 0x5a || bits(8) !== 0x68) throw new Error('ROS 1 bag: bad bzip2 stream');
      const level = bits(8) - 0x30;
      const tt = new Uint32Array(level * 100000);
      for (;;) {
        const m1 = bits(24);
        const m2 = bits(24);
        if (m1 === 0x177245 && m2 === 0x385090) {  // end of stream
          bits(16);
          bits(16);
          alignByte();
          break;
        }
        if (m1 !== 0x314159 || m2 !== 0x265359) throw new Error('ROS 1 bag: bad bzip2 block');
        bits(16);  // block CRC
        bits(16);
        if (bit()) throw new Error('ROS 1 bag: randomised bzip2 blocks are not supported');
        const origPtr = bits(24);
        // The bytes in use.
        const used = bits(16);
        const seqToUnseq = [];
        for (let i = 0; i < 16; i++) {
          if (used & (0x8000 >> i)) {
            const sub = bits(16);
            for (let j = 0; j < 16; j++) if (sub & (0x8000 >> j)) seqToUnseq.push(i * 16 + j);
          }
        }
        const alphaSize = seqToUnseq.length + 2;
        const nGroups = bits(3);
        const nSelectors = bits(15);
        const mtfGroups = [0, 1, 2, 3, 4, 5].slice(0, nGroups);
        const selectors = new Uint8Array(nSelectors);
        for (let i = 0; i < nSelectors; i++) {
          let j = 0;
          while (bit()) j++;
          const g = mtfGroups[j];
          mtfGroups.splice(j, 1);
          mtfGroups.unshift(g);
          selectors[i] = g;
        }
        // Canonical Huffman tables: per group, codes by length.
        const tables = [];
        for (let g = 0; g < nGroups; g++) {
          const lengths = new Uint8Array(alphaSize);
          let len = bits(5);
          for (let s = 0; s < alphaSize; s++) {
            while (bit()) len += bit() ? -1 : 1;
            lengths[s] = len;
          }
          let minLen = 32, maxLen = 0;
          for (const l of lengths) { minLen = Math.min(minLen, l); maxLen = Math.max(maxLen, l); }
          const perm = [];
          for (let l = minLen; l <= maxLen; l++) for (let s = 0; s < alphaSize; s++) if (lengths[s] === l) perm.push(s);
          const limit = new Int32Array(maxLen + 2);
          const base = new Int32Array(maxLen + 2);
          let code = 0, k = 0;
          for (let l = minLen; l <= maxLen; l++) {
            const n = lengths.filter((x) => x === l).length;
            base[l] = k - code;  // perm index = code + base
            code += n;
            k += n;
            limit[l] = code - 1;
            code <<= 1;
          }
          tables.push({ minLen, maxLen, limit, base, perm });
        }
        // MTF/RLE2 symbols -> block bytes.
        const block = new Uint8Array(level * 100000);
        const mtf = new Uint8Array(256);
        for (let i = 0; i < seqToUnseq.length; i++) mtf[i] = i;
        const unseq = Uint8Array.from(seqToUnseq);
        let n = 0;
        let run = 0, runWeight = 1;
        const flushRun = () => {
          const b = unseq[mtf[0]];
          block.fill(b, n, n + run);
          n += run;
          run = 0;
          runWeight = 1;
        };
        for (let sel = 0, left = 0, t = null; ; left--) {
          if (left === 0) { t = tables[selectors[sel++]]; left = 50; }
          let l = t.minLen;
          let v = bits(l);
          while (v > t.limit[l]) { l++; v = (v << 1) | bit(); }
          const sym = t.perm[v + t.base[l]];
          if (sym <= 1) {  // RUNA, RUNB
            run += (sym + 1) * runWeight;
            runWeight <<= 1;
            continue;
          }
          if (run) flushRun();
          if (sym === alphaSize - 1) break;  // end of block
          const idx = sym - 1;
          const u = mtf[idx];
          mtf.copyWithin(1, 0, idx);
          mtf[0] = u;
          block[n++] = unseq[u];
        }
        // Inverse BWT.
        const counts = new Uint32Array(256);
        for (let i = 0; i < n; i++) counts[block[i]]++;
        const start = new Uint32Array(256);
        for (let b = 0, s = 0; b < 256; b++) { start[b] = s; s += counts[b]; }
        for (let i = 0; i < n; i++) tt[start[block[i]]++] = i;
        // RLE1: four equal bytes are followed by a count of more.
        let p = tt[origPtr];
        let last = -1, same = 0;
        for (let i = 0; i < n; i++) {
          const b = block[p];
          p = tt[p];
          if (same === 4) {
            out.fill(last, o, o + b);
            o += b;
            same = 0;
            last = -1;
            continue;
          }
          if (b === last) same++; else { same = 1; last = b; }
          out[o++] = b;
        }
      }
    }
    if (o !== size) throw new Error(`ROS 1 bag: bzip2 chunk is ${o} bytes, expected ${size}`);
    return out;
  }

  return { isBag, open, lz4Frame, bunzip2 };
})();

if (typeof module !== 'undefined') module.exports = Ros1Bag;
