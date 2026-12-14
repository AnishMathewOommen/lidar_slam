// Runs the WebAssembly odometry (web/build_wasm.sh --target node) over test bags as the page's
// worker does, and checks the run report (docs/demo/run_diagnostics.js): web/make_test_bag.py's
// test_trouble (it starts in a featureless corridor for 2 s, then 1 s of data is missing) must
// report the corridor as weak_geometry and the gap, and the healthy bags must report nothing. With
// --clip it also checks an LSWC2 clip (the demo drives) reports nothing.
//
//   node web/run_diagnostics_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR [--clip CLIP.lswc2.gz]
'use strict';
const fs = require('fs');
const path = require('path');
const zlib = require('zlib');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');
const RunDiagnostics = require('../docs/demo/run_diagnostics.js');

const args = process.argv.slice(2);
const clipAt = args.indexOf('--clip');
const clip = clipAt >= 0 ? args.splice(clipAt, 2)[1] : null;
const [modulePath, paramsPath, bagsDir] = args;
if (!bagsDir) {
  console.error('usage: node web/run_diagnostics_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR [--clip CLIP]');
  process.exit(2);
}
const baseParams = JSON.parse(fs.readFileSync(paramsPath, 'utf8'));

function openBag(dir) {
  const file = path.join(dir, fs.readdirSync(dir).find((f) => /\.(db3|mcap)$/.test(f)));
  const fd = fs.openSync(file, 'r');
  return Rosbag2.openStorage(Rosbag2.blockCache({
    size: fs.fstatSync(fd).size,
    readAt(o, l) {
      const b = Buffer.alloc(l);
      fs.readSync(fd, b, 0, l, o);
      return new Uint8Array(b.buffer, b.byteOffset, l);
    },
  }), path.basename(file));
}

// The odometry over a sequence of events; returns what the page collects for the report.
async function odometry(feed, params) {
  const M = await require(path.resolve(modulePath))();
  if (!M.ccall('slam_create', 'number', ['string'], [JSON.stringify(params)])) throw new Error('slam_create failed');
  const run = { times: [], positions: [], quaternions: [], diagnostics: [], warnings: [] };
  const take = () => {
    for (let i = 0; i < M._slam_output_count(); i++) {
      const p = M._slam_output_pose(i) / 8;
      const d = M._slam_output_diagnostics(i) / 8;
      run.times.push(M.HEAPF64[p]);
      run.positions.push(...M.HEAPF64.subarray(p + 1, p + 4));
      run.quaternions.push(...M.HEAPF64.subarray(p + 4, p + 8));
      run.diagnostics.push(...M.HEAPF64.subarray(d, d + 2));
    }
    M._slam_clear_outputs();
    for (let i = 0; i < M._slam_warning_count(); i++) {
      run.warnings.push({ time: M._slam_warning_time(i), text: M.UTF8ToString(M._slam_warning_text(i)) });
    }
    M._slam_clear_warnings();
  };
  feed(M, take);
  take();
  return {
    times: Float64Array.from(run.times), positions: Float64Array.from(run.positions),
    quaternions: Float64Array.from(run.quaternions), diagnostics: Float64Array.from(run.diagnostics),
    warnings: run.warnings,
  };
}

function bagFeed(bag) {
  return (M, take) => {
    const lidar = bag.topics.find((t) => Rosbag2.CLOUD_TYPES.includes(t.type));
    const imu = bag.topics.find((t) => t.type === 'sensor_msgs/msg/Imu');
    const imuPtr = M._malloc(48);
    let cap = 0;
    let ptr = 0;
    for (const m of bag.messages([lidar.id, imu.id])) {
      if (m.topicId === imu.id) {
        const s = Rosbag2.decodeImu(m.data, m.encoding);
        M.HEAPF64.set(s.values, imuPtr / 8);
        M._slam_add_imu(s.sec, s.nsec, imuPtr);
      } else {
        const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
        if (c.data.length > cap) { if (cap) M._free(ptr); cap = c.data.length; ptr = M._malloc(cap); }
        M.HEAPU8.set(c.data, ptr);
        M.ccall('slam_add_cloud', 'number', ['number', 'number', 'number', 'number', 'number', 'number', 'number', 'string'],
          [c.sec, c.nsec, c.width * c.height, 1, c.pointStep, ptr, c.data.length, JSON.stringify(c.fields)]);
      }
      take();
    }
  };
}

// An LSWC2 clip (web/make_clip.py) in time order, as slam_worker.js clipEvents.
function clipFeed(file) {
  const buffer = zlib.gunzipSync(fs.readFileSync(file));
  const b = buffer.buffer.slice(buffer.byteOffset, buffer.byteOffset + buffer.length);
  const dv = new DataView(b);
  const jsonLen = dv.getUint32(8, true);
  const header = JSON.parse(Buffer.from(b, 12, jsonLen).toString());
  return (M, take) => {
    let off = 12 + jsonLen;
    const imus = [];
    for (let i = 0; i < header.n_imu; i++, off += 56) imus.push({ sec: dv.getInt32(off, true), nsec: dv.getUint32(off + 4, true), off: off + 8 });
    const imuPtr = M._malloc(48);
    let next = 0;
    const before = (a, sec, nsec) => a.sec < sec || (a.sec === sec && a.nsec <= nsec);
    const addImu = (m) => { M.HEAPU8.set(new Uint8Array(b, m.off, 48), imuPtr); M._slam_add_imu(m.sec, m.nsec, imuPtr); take(); };
    for (let k = 0; k < header.n_scans; k++) {
      const sec = dv.getInt32(off, true);
      const nsec = dv.getUint32(off + 4, true);
      const n = dv.getUint32(off + 8, true);
      off += 12;
      const xyz = M._malloc(n * 6);
      const dt = M._malloc(n * 2);
      const decode = (dst, stride, c) => {
        const src = new Uint16Array(b.slice(off, off + n * 2));
        let v = 0;
        for (let i = 0; i < n; i++) { v += (src[i] >>> 1) ^ -(src[i] & 1); dst[i * stride + c] = v; }
        off += n * 2;
      };
      const xyzArr = new Int16Array(n * 3);
      for (let c = 0; c < 3; c++) decode(xyzArr, 3, c);
      const dtArr = new Uint16Array(n);
      decode(dtArr, 1, 0);
      M.HEAPU8.set(new Uint8Array(xyzArr.buffer), xyz);
      M.HEAPU8.set(new Uint8Array(dtArr.buffer), dt);
      while (next < imus.length && before(imus[next], sec, nsec)) addImu(imus[next++]);
      M._slam_add_scan(sec, nsec, n, xyz, dt);
      take();
      M._free(xyz);
      M._free(dt);
    }
    while (next < imus.length) addImu(imus[next++]);
  };
}

const bagParams = { ...baseParams, imu_acceleration_unit: 'auto', lidar_topic: '/livox/lidar', imu_topic: '/livox/imu' };
(async () => {
  const failures = [];
  const show = (name, issues) => console.log(`${name}: ${issues.length ? issues.map((i) =>
    `${i.kind} ${i.start.toFixed(1)}-${i.end.toFixed(1)} s ${JSON.stringify(i.params)}`).join('; ') : 'no issues'}`);
  for (const name of ['test_sqlite3', 'test_gnss']) {
    const issues = RunDiagnostics.analyze(await odometry(bagFeed(openBag(path.join(bagsDir, name))), bagParams));
    show(name, issues);
    if (issues.length) failures.push(`${name}: expected no issues`);
  }
  const trouble = await odometry(bagFeed(openBag(path.join(bagsDir, 'test_trouble'))), bagParams);
  const issues = RunDiagnostics.analyze(trouble);
  show('test_trouble', issues);
  const t0 = trouble.times[0];
  // The corridor is the first 20 scans (0-2 s); the gap starts after scan 70.
  const corridor = issues.find((i) => i.kind === 'weak_geometry');
  if (!corridor || corridor.start - t0 > 0.8 || corridor.end - t0 < 1.5 || corridor.end - t0 > 2.6) {
    failures.push(`test_trouble: no weak_geometry over the corridor (0-2 s): ${JSON.stringify(corridor)}`);
  }
  const gap = issues.find((i) => i.kind === 'gap');
  if (!gap || Math.abs(gap.params.seconds - 1.1) > 0.15 || Math.abs(gap.start - t0 - 7.0) > 0.2) {
    failures.push(`test_trouble: no ~1 s gap after 7.0 s: ${JSON.stringify(gap)}`);
  }
  if (clip) {
    const healthy = RunDiagnostics.analyze(await odometry(clipFeed(clip), baseParams));
    show(path.basename(clip), healthy);
    if (healthy.length) failures.push(`${clip}: expected no issues`);
  }
  if (failures.length) {
    console.error(failures.join('\n'));
    process.exit(1);
  }
  console.log('run report OK');
})().catch((e) => {
  console.error(e);
  process.exit(1);
});
