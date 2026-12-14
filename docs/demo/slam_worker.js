// Runs lidar_slam's odometry in the browser: RKO-LIO (slam_web.js, web/build_wasm.sh, WebAssembly)
// on an LSWC2 clip (web/make_clip.py) or on the user's rosbag2 (rosbag2_reader.js), which is first
// checked by the browser doctor (bag_doctor.js). Streams poses and map points to the page, and,
// with loop closure on, every output frame to the graph_based_slam backend, which runs in parallel
// in backend_worker.js (over the MessagePort the page passes in). Nothing leaves the device.
//
// When the page is cross-origin isolated (coi-sw.js), the worker loads the multi-threaded build
// (slam_web_mt.js, build_wasm.sh --threads: RKO-LIO's loops on a thread pool, with the same poses
// and points as the single-threaded one) if the site has it; the page learns which from
// { type: 'odometry-info', threads } on start.
/* global importScripts, createSlamModule, Rosbag2, BagDoctor, ScanMerge, fzstd */
let threads = 1;
if (self.crossOriginIsolated === true && typeof SharedArrayBuffer === 'function') {
  try {
    importScripts('slam_web_mt.js');
    threads = Math.max(1, Math.min(8, navigator.hardwareConcurrency || 1));
  } catch (err) {
    threads = 1;
  }
}
if (threads === 1) importScripts('slam_web.js');
importScripts('ros1_bag.js', 'rosbag2_reader.js', 'sensor_presets.js', 'bag_doctor.js', 'scan_merge.js');

// Views of the module's memory. Taken afresh each time: in the multi-threaded build another thread
// can grow the (shared) memory, which leaves the module's own HEAP* views short.
const heap = (M, Type) => new Type(M.wasmMemory ? M.wasmMemory.buffer : M.HEAPU8.buffer);
// The threaded build's own workers load the module script again; in a worker the module cannot
// tell its URL itself.
const slamModule = () => createSlamModule(threads > 1
  ? { mainScriptUrlOrBlob: new URL('slam_web_mt.js', self.location.href).href } : {});

// How many frames the odometry may run ahead of the backend (bounds the frames queued in memory),
// and how they travel: in batches, since every message costs the receiving worker a few ms.
const MAX_FRAMES_AHEAD = 64;
const FRAME_BATCH = 16;
const FRAME_BATCH_MS = 50;

let paused = false;
let speed = 1; // multiple of real time; 0 = as fast as possible
let bag = null; // { reader, name } of the inspected rosbag2

self.onmessage = async (event) => {
  const msg = event.data;
  const fail = (e) => self.postMessage({
    type: 'error', message: String(e && e.message || e), code: e && e.code, params: e && e.params,
  });
  if (msg.type === 'start') run(msg).catch(fail);
  if (msg.type === 'inspect') inspect(msg.files).catch(fail);
  if (msg.type === 'diagnose') diagnoseBag(msg.lidarId, msg.imuId);
  if (msg.type === 'pause') paused = msg.paused;
  if (msg.type === 'speed') speed = msg.speed;
};

// ------------------------------------------------------------------------------ rosbag2 input ---
// A File read synchronously (worker-only FileReaderSync), through a block cache.
function fileSource(file) {
  const reader = new FileReaderSync();
  return Rosbag2.blockCache({
    size: file.size,
    readAt: (offset, length) => new Uint8Array(reader.readAsArrayBuffer(file.slice(offset, offset + length))),
  });
}


// A deflated zip entry, inflated into the origin-private file system (OPFS), or into memory where
// OPFS is not available.
async function inflateEntry(file, entry) {
  const stream = file.slice(entry.dataOffset, entry.dataOffset + entry.compressedSize).stream()
    .pipeThrough(new DecompressionStream('deflate-raw'));
  const reader = stream.getReader();
  const progress = (done) => self.postMessage({ type: 'unpack', name: entry.name, done, total: entry.size });
  const tooBig = 'this browser has too little free storage to unzip the bag ' +
    `(${(entry.size / 1e9).toFixed(1)} GB). Unzip it on your computer and choose its .db3 or .mcap file instead.`;
  const storageFull = () => Object.assign(new Error(tooBig), { code: 'storage_full', params: { size: (entry.size / 1e9).toFixed(1) } });
  let handle = null;
  try {
    const estimate = navigator.storage.estimate ? await navigator.storage.estimate() : null;
    if (estimate && estimate.quota - estimate.usage < entry.size * 1.05 && entry.size > 1.5e9) throw storageFull();
    const root = await navigator.storage.getDirectory();
    const name = 'lidarslam-bag-' + entry.name.replace(/[^A-Za-z0-9._-]/g, '_');
    await root.removeEntry(name).catch(() => {});
    handle = await (await root.getFileHandle(name, { create: true })).createSyncAccessHandle();
    handle.truncate(0);
  } catch (e) {
    if (e.message === tooBig) throw e;
    handle = null;
  }
  let offset = 0;
  let lastReport = 0;
  const chunks = [];
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    if (handle) {
      try {
        handle.write(value, { at: offset });
      } catch (e) {
        handle.close();
        throw storageFull();
      }
    } else {
      chunks.push(value);
    }
    offset += value.length;
    if (offset - lastReport > 16 << 20) { progress(offset); lastReport = offset; }
  }
  progress(offset);
  if (handle) {
    handle.flush();
    return Rosbag2.blockCache({ size: offset, readAt: (o, l) => { const b = new Uint8Array(l); handle.read(b, { at: o }); return b; } });
  }
  if (offset > 1.8e9) throw storageFull();
  const all = new Uint8Array(offset);
  let p = 0;
  for (const c of chunks) { all.set(c, p); p += c.length; }
  return { size: offset, readAt: (o, l) => all.subarray(o, o + l) };
}

const mcapOptions = {
  zstd: (data, size) => {
    if (typeof fzstd === 'undefined') importScripts('https://cdn.jsdelivr.net/npm/fzstd@0.1.1/umd/index.js');
    return fzstd.decompress(data, new Uint8Array(size));
  },
};

// The storage files of the upload: a .zip of the bag directory, the bag directory's files, or a
// single .db3/.mcap; split bags (_0, _1, ...) are read in name order as one bag.
async function openBag(files) {
  const storages = [];
  const isStorage = (n) => /\.(db3|mcap|bag)$/i.test(n);
  for (const file of files) {
    if (/\.zip$/i.test(file.name)) {
      const zip = fileSource(file);
      const entries = Rosbag2.zipEntries(zip).filter((e) => isStorage(e.name))
        .sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true }));
      if (!entries.length) throw new Error(`${file.name} has no .db3 or .mcap file`);
      for (const entry of entries) {
        if (entry.method === 0) storages.push({ name: entry.name, source: Rosbag2.storedEntrySource(zip, entry) });
        else if (entry.method === 8) storages.push({ name: entry.name, source: await inflateEntry(file, entry) });
        else throw new Error(`${entry.name}: zip compression method ${entry.method} is not supported`);
      }
    } else if (isStorage(file.name)) {
      storages.push({ name: file.name, source: fileSource(file) });
    }
  }
  if (!storages.length) {
    throw Object.assign(new Error('choose a rosbag2: its .zip, its folder, or its .db3/.mcap file'), { code: 'no_storage' });
  }
  storages.sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true }));
  const readers = storages.map((s) => Rosbag2.openStorage(s.source, s.name, mcapOptions));
  if (readers.length === 1) return { reader: readers[0], name: storages[0].name };
  // Several files: topics by name across them.
  const byName = new Map();
  for (const r of readers) {
    for (const t of r.topics) {
      const known = byName.get(t.name);
      if (known) known.count = (known.count || 0) + (t.count || 0);
      else byName.set(t.name, { ...t, id: byName.size });
    }
  }
  const topics = [...byName.values()];
  return {
    name: storages.map((s) => s.name).join(', '),
    reader: {
      format: readers[0].format,
      topics,
      * messages(ids) {
        const names = new Set(topics.filter((t) => ids.includes(t.id)).map((t) => t.name));
        for (const r of readers) {
          const local = new Map(r.topics.filter((t) => names.has(t.name)).map((t) => [t.id, byName.get(t.name).id]));
          for (const m of r.messages([...local.keys()])) yield { ...m, topicId: local.get(m.topicId) };
        }
      },
    },
  };
}

async function inspect(files) {
  bag = null;
  self.postMessage({ type: 'inspecting' });
  bag = await openBag(files);
  diagnoseBag();
}

function diagnoseBag(lidarId, imuId) {
  if (!bag) return;
  const report = BagDoctor.diagnose(bag.reader, Rosbag2, { lidarId, imuId });
  self.postMessage({
    type: 'doctor', name: bag.name, format: bag.reader.format, report,
    topics: bag.reader.topics.map((t) => ({ id: t.id, name: t.name, type: t.type, count: t.count })),
  });
}

// The events of the chosen topics in bag order: { kind: 'imu', sec, nsec, values },
// { kind: 'cloud', sec, nsec, width, height, pointStep, data, fieldsJson }, keeping every
// keepEvery-th point of each cloud, and { kind: 'gnss', fix } of the GNSS topic if there is one.
function* bagEvents(lidarId, imuId, keepEvery, gnssId) {
  const lidar = bag.reader.topics.find((t) => t.id === lidarId);
  yield { kind: 'header', nScans: lidar && lidar.count ? lidar.count : 0 };
  const ids = gnssId !== undefined && gnssId !== null ? [lidarId, imuId, gnssId] : [lidarId, imuId];
  // Fast scans (50, 100 Hz) joined into 0.1 s ones (scan_merge.js); 10 Hz sweeps pass as they are.
  const merger = ScanMerge.merger(0.1);
  for (const m of bag.reader.messages(ids)) {
    if (m.topicId === gnssId) {
      const f = Rosbag2.decodeNavSatFix(m.data, m.encoding);
      yield { kind: 'gnss', fix: { t: f.sec + f.nsec * 1e-9, status: f.status, latitude: f.latitude, longitude: f.longitude, altitude: f.altitude } };
      continue;
    }
    if (m.topicId === imuId) {
      const s = Rosbag2.decodeImu(m.data, m.encoding);
      yield { kind: 'imu', sec: s.sec, nsec: s.nsec, values: new Float64Array(s.values) };
      continue;
    }
    const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
    if (c.velodyne) {  // raw packets: decoded by the odometry module (web/velodyne_web.cpp)
      yield { kind: 'velodyne', sec: c.sec, nsec: c.nsec, n: c.width, ...c.velodyne };
      continue;
    }
    if (c.isBigEndian) throw new Error('big-endian point clouds are not supported');
    const step = c.pointStep;
    const n = c.width * c.height;
    let data = c.data;
    let width = n;
    if (keepEvery > 1 || c.rowStep !== c.width * step) {
      const keep = Math.ceil(n / Math.max(1, keepEvery));
      data = new Uint8Array(keep * step);
      width = 0;
      for (let i = 0; i < n; i += Math.max(1, keepEvery)) {
        const row = Math.floor(i / c.width);
        const at = row * c.rowStep + (i % c.width) * step;
        data.set(c.data.subarray(at, at + step), width * step);
        width += 1;
      }
      data = data.subarray(0, width * step);
    }
    yield* merger.push({
      kind: 'cloud', sec: c.sec, nsec: c.nsec, n: width, width, height: 1, pointStep: step, data,
      fieldsJson: JSON.stringify(c.fields),
    });
  }
  yield* merger.flush();
}

async function fetchClip(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`clip download failed: ${response.status}`);
  const total = Number(response.headers.get('content-length')) || 0;
  const reader = response.body.getReader();
  const chunks = [];
  let received = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    received += value.length;
    self.postMessage({ type: 'download', received, total });
  }
  const gz = new Blob(chunks).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(gz).arrayBuffer();
}

function zigzagDeltaDecode(src, n, out, stride, offset) {
  let value = 0;
  for (let i = 0; i < n; i++) {
    const z = src[i];
    value += (z >>> 1) ^ -(z & 1);
    out[i * stride + offset] = value;
  }
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

// The events of an LSWC2 clip in time order: { kind: 'imu', sec, nsec, values (Float64Array 6) }
// and { kind: 'scan', sec, nsec, n, xyz (Int16Array, cm), dt (Uint16Array, 2 µs) }.
function* clipEvents(buffer) {
  const dv = new DataView(buffer);
  const magic = new TextDecoder().decode(new Uint8Array(buffer, 0, 5));
  if (magic !== 'LSWC2') throw new Error('not an LSWC2 clip');
  const jsonLen = dv.getUint32(8, true);
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 12, jsonLen)));
  let off = 12 + jsonLen;
  const imus = [];
  for (let i = 0; i < header.n_imu; i++, off += 56) {
    imus.push({ sec: dv.getInt32(off, true), nsec: dv.getUint32(off + 4, true), off: off + 8 });
  }
  const before = (a, sec, nsec) => a.sec < sec || (a.sec === sec && a.nsec <= nsec);
  const imuEvent = (m) => ({ kind: 'imu', sec: m.sec, nsec: m.nsec, values: new Float64Array(buffer.slice(m.off, m.off + 48)) });
  let nextImu = 0;
  yield { kind: 'header', nScans: header.n_scans, header };
  for (let k = 0; k < header.n_scans; k++) {
    const sec = dv.getInt32(off, true);
    const nsec = dv.getUint32(off + 4, true);
    const n = dv.getUint32(off + 8, true);
    off += 12;
    const xyz = new Int16Array(n * 3);
    const dt = new Uint16Array(n);
    for (let c = 0; c < 3; c++) {
      zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, xyz, 3, c);
      off += n * 2;
    }
    zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, dt, 1, 0);
    off += n * 2;
    while (nextImu < imus.length && before(imus[nextImu], sec, nsec)) yield imuEvent(imus[nextImu++]);
    yield { kind: 'scan', sec, nsec, n, xyz, dt };
  }
  while (nextImu < imus.length) yield imuEvent(imus[nextImu++]);
}

async function run(msg) {
  const fromBag = msg.source === 'bag';
  if (fromBag && !bag) throw new Error('no rosbag2 is open');
  const [M, buffer, paramsText] = await Promise.all([
    slamModule(), fromBag ? null : fetchClip(msg.clipUrl),
    msg.params || fetch(msg.paramsUrl).then((r) => r.text())]);
  // Velodyne packets: as lidarslam's odometry does, per-point times count from the scan stamp
  // (lidar_timestamps.force_relative) unless the parameters say otherwise, and the velodyne.*
  // parameters set the decoder (lidarslam_core/python/lidarslam/velodyne.py).
  const lidarTopic = fromBag && bag.reader.topics.find((t) => t.id === msg.lidarId);
  const velodyneInput = !!lidarTopic && lidarTopic.type === Rosbag2.VELODYNE_TYPE;
  const values = JSON.parse(paramsText);
  if (velodyneInput && !('lidar_timestamps.force_relative' in values) && !('lidar_timestamps.force_absolute' in values)) {
    values['lidar_timestamps.force_relative'] = true;
  }
  self.postMessage({ type: 'odometry-info', threads });
  if (!M.ccall('slam_create', 'number', ['string'], [JSON.stringify(values)])) throw new Error('slam_create failed');
  let velodyneReady = false;
  let packetsCap = 0;
  let packetsPtr = 0;
  const velodyneFields = velodyneInput ? M.UTF8ToString(M._velodyne_fields_json()) : '';
  const ensureVelodyne = async (detected) => {
    if (velodyneReady) return;
    const model = values['velodyne.model'] || detected || 'VLP16';
    const calibrations = await fetch('velodyne_calibrations.json').then((r) => r.json());
    if (!calibrations[model]) throw new Error(`no Velodyne calibration for model ${model} (VLP16, 32C, 32E, VLS128)`);
    const lasers = M.ccall('velodyne_create', 'number', ['string', 'string', 'number', 'number', 'number', 'number'],
      [JSON.stringify(calibrations[model]), model, values['velodyne.min_range'] ?? 0.9, values['velodyne.max_range'] ?? 200.0,
        values['velodyne.view_direction'] ?? 0.0, values['velodyne.view_width'] ?? 2 * Math.PI]);
    if (!lasers) throw new Error('the Velodyne calibration could not be loaded');
    velodyneReady = true;
  };
  // The backend worker's port (loop closure on): frames go out in order, acknowledged one by one.
  const backend = msg.backendPort || null;
  let sent = 0;
  let acked = 0;
  let wake = null;
  if (backend) {
    backend.onmessage = (e) => {
      acked = e.data.processed;
      if (wake) { wake(); wake = null; }
    };
  }
  // The loop below runs without returning to the event loop, so acknowledgements queue up unread;
  // a zero-delay yield (a message to itself) lets them all in before deciding to wait for more.
  const self2 = new MessageChannel();
  let yielded = null;
  self2.port1.onmessage = () => yielded();
  const yieldNow = () => new Promise((resolve) => { yielded = resolve; self2.port2.postMessage(0); });
  // Frames waiting to go to the backend in one message.
  let batch = [];
  let transfer = [];
  let batchStart = 0;
  const flush = () => {
    if (!batch.length) return;
    backend.postMessage({ type: 'frames', frames: batch }, transfer);
    sent += batch.length;
    batch = [];
    transfer = [];
  };
  const backendCatchUp = async () => {
    if (backend && batch.length && performance.now() - batchStart > FRAME_BATCH_MS) flush();
    if (!backend || sent - acked <= MAX_FRAMES_AHEAD) return;
    await yieldNow();
    while (sent - acked > MAX_FRAMES_AHEAD) await new Promise((resolve) => { wake = resolve; });
  };

  const imuPtr = M._malloc(48);
  let scanCap = 0;
  let xyzPtr = 0;
  let dtPtr = 0;
  let nScans = 0;
  let scan = 0;
  let firstStamp = null;
  let lastStamp = 0;
  const wallStart = performance.now();
  let computeMs = 0;

  let dataPtr = 0;
  let dataCap = 0;
  const events = fromBag ? bagEvents(msg.lidarId, msg.imuId, msg.keepEvery || 1, msg.gnssId) : clipEvents(buffer);
  for (const ev of events) {
    if (ev.kind === 'header') {
      nScans = ev.nScans;
      self.postMessage({ type: 'header', nScans });
      continue;
    }
    if (ev.kind === 'gnss') {
      self.postMessage({ type: 'gnss', fix: ev.fix });
      continue;
    }
    if (ev.kind === 'imu') {
      // Timed too: the driver registers a scan once the IMU samples after it are in, so most of
      // the odometry's work runs in this call.
      const t0 = performance.now();
      heap(M, Float64Array).set(ev.values, imuPtr / 8);
      M._slam_add_imu(ev.sec, ev.nsec, imuPtr);
      computeMs += performance.now() - t0;
      // A scan's output can come with the IMU samples after it (the driver waits for them).
      if (M._slam_output_count() > 0) takeOutputs(0, lastStamp);
      continue;
    }
    while (paused) await sleep(100);
    await backendCatchUp();
    const stamp = ev.sec + ev.nsec * 1e-9;
    if (firstStamp === null) firstStamp = stamp;
    if (speed > 0) {
      const due = (stamp - firstStamp) / speed * 1000 - (performance.now() - wallStart);
      if (due > 0) await sleep(due);
    }
    const n = ev.n;
    if (ev.kind === 'velodyne') {
      await ensureVelodyne(ev.model);
      if (ev.packets.length > packetsCap) {
        if (packetsCap) M._free(packetsPtr);
        packetsCap = ev.packets.length;
        packetsPtr = M._malloc(packetsCap);
      }
      const t0 = performance.now();
      heap(M, Uint8Array).set(ev.packets, packetsPtr);
      const points = M._velodyne_decode(ev.sec, ev.nsec, ev.count, packetsPtr);
      const ok = points >= 0 && M.ccall('slam_add_cloud', 'number',
        ['number', 'number', 'number', 'number', 'number', 'number', 'number', 'string'],
        [ev.sec, ev.nsec, points, 1, 22, M._velodyne_cloud(), points * 22, velodyneFields]);
      if (!ok) {
        throw Object.assign(new Error('the odometry could not use a Velodyne scan (see the browser console)'), { code: 'bad_cloud' });
      }
      computeMs += performance.now() - t0;
      scan += 1;
      lastStamp = stamp;
      takeOutputs(points, stamp);
      continue;
    }
    if (ev.kind === 'cloud') {
      if (ev.data.length > dataCap) {
        if (dataCap) M._free(dataPtr);
        dataCap = ev.data.length;
        dataPtr = M._malloc(dataCap);
      }
      const t0 = performance.now();
      heap(M, Uint8Array).set(ev.data, dataPtr);
      const ok = M.ccall('slam_add_cloud', 'number',
        ['number', 'number', 'number', 'number', 'number', 'number', 'number', 'string'],
        [ev.sec, ev.nsec, ev.width, ev.height, ev.pointStep, dataPtr, ev.data.length, ev.fieldsJson]);
      if (!ok) {
        throw Object.assign(new Error('the odometry could not use a point cloud (see the browser console)'), { code: 'bad_cloud' });
      }
      computeMs += performance.now() - t0;
      scan += ev.parts || 1;
      lastStamp = stamp;
      takeOutputs(n, stamp);
      continue;
    }
    if (n > scanCap) {
      if (scanCap) { M._free(xyzPtr); M._free(dtPtr); }
      scanCap = n;
      xyzPtr = M._malloc(n * 6);
      dtPtr = M._malloc(n * 2);
    }
    const t0 = performance.now();
    heap(M, Uint8Array).set(new Uint8Array(ev.xyz.buffer, 0, n * 6), xyzPtr);
    heap(M, Uint8Array).set(new Uint8Array(ev.dt.buffer, 0, n * 2), dtPtr);
    M._slam_add_scan(ev.sec, ev.nsec, n, xyzPtr, dtPtr);
    computeMs += performance.now() - t0;
    scan += 1;
    lastStamp = stamp;
    takeOutputs(n, stamp);
  }
  if (backend) {
    flush();
    backend.postMessage({ type: 'end' });
  }
  self.postMessage({ type: 'done', computeMs, backend: !!backend });

  // The odometry outputs so far: to the page, and (time, pose, deskewed scan) to the backend
  // worker. Their submaps come from the backend (submap -2 here: not known yet; -1: no backend).
  function takeOutputs(scanPoints, stamp) {
    const count = M._slam_output_count();
    const poses = new Float64Array(count * 8);
    const diagnostics = new Float64Array(count * 2);  // speed, turn rate (the run report)
    const pointCounts = new Uint32Array(count);
    const submapIds = new Int32Array(count).fill(backend ? -2 : -1);
    let pointTotal = 0;
    for (let i = 0; i < count; i++) pointTotal += M._slam_output_point_count(i);
    const points = new Float32Array(pointTotal * 3);
    let p = 0;
    for (let i = 0; i < count; i++) {
      const outPose = M._slam_output_pose(i) / 8;
      poses.set(heap(M, Float64Array).subarray(outPose, outPose + 8), i * 8);
      const d = M._slam_output_diagnostics(i) / 8;
      diagnostics.set(heap(M, Float64Array).subarray(d, d + 2), i * 2);
      const m = M._slam_output_point_count(i);
      const src = M._slam_output_points(i) / 4;
      points.set(heap(M, Float32Array).subarray(src, src + m * 3), p);
      p += m * 3;
      pointCounts[i] = m;
      if (backend) {
        const frame = heap(M, Float32Array).slice(src, src + m * 3);
        const pose = poses.slice(i * 8 + 1, i * 8 + 8);
        if (!batch.length) batchStart = performance.now();
        batch.push({ time: poses[i * 8], pose, points: frame });
        transfer.push(frame.buffer, pose.buffer);
        if (batch.length >= FRAME_BATCH) flush();
      }
    }
    M._slam_clear_outputs();
    const warnings = [];
    for (let i = 0; i < M._slam_warning_count(); i++) {
      warnings.push({ time: M._slam_warning_time(i), text: M.UTF8ToString(M._slam_warning_text(i)) });
    }
    M._slam_clear_warnings();
    self.postMessage({
      type: 'progress', scan, nScans, scanPoints, dataSeconds: stamp - firstStamp, computeMs,
      poses, points, pointCounts, submapIds, diagnostics, warnings,
    }, [poses.buffer, points.buffer, pointCounts.buffer, submapIds.buffer, diagnostics.buffer]);
  }
}
