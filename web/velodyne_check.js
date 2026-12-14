// Checks the browser's Velodyne packet decoding (web/velodyne_web.cpp in the odometry module) on
// web/make_test_bag.py's test_velodyne (the demo clip's first 100 scans as VLP-16 packets):
//
// 1. with --native-out DIR, writes the scans' packets (DIR/scans.bin) and the WebAssembly
//    decoder's clouds in hex (DIR/wasm.txt); with --compare NATIVE.txt (the native build of the
//    same file, -DVELODYNE_WEB_MAIN, on scans.bin) checks the clouds against it: the same points,
//    rings, intensities and times exactly, x/y/z within 1e-5 m (the two libm's sin/cos tables
//    differ in the last bit);
// 2. maps the bag with the WebAssembly odometry as the page's worker does (force_relative, the
//    model from the packets' product id) and compares the trajectory with the clip's reference
//    (web/demo_reference.tum): the VLP-16 sees a thinner copy of the scans, re-timed by the packet
//    layout, so it must stay within MAX_ERROR_M of it over the 10 s.
//
//   node web/velodyne_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR REFERENCE.tum
//     [--native-out DIR] [--compare NATIVE.txt]
'use strict';
const fs = require('fs');
const path = require('path');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');

const MAX_ERROR_M = 1.0;
const args = process.argv.slice(2);
const option = (name) => {
  const at = args.indexOf(name);
  return at >= 0 ? args.splice(at, 2)[1] : null;
};
const nativeOut = option('--native-out');
const compare = option('--compare');
const [modulePath, paramsPath, bagsDir, referencePath] = args;
if (!referencePath) {
  console.error('usage: node web/velodyne_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR REFERENCE.tum [--native-out DIR]');
  process.exit(2);
}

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

(async () => {
  const M = await require(path.resolve(modulePath))();
  const calibrations = JSON.parse(fs.readFileSync(path.join(__dirname, '../docs/demo/velodyne_calibrations.json'), 'utf8'));
  const bag = openBag(path.join(bagsDir, 'test_velodyne'));
  const lidar = bag.topics.find((t) => t.type === Rosbag2.VELODYNE_TYPE);
  const imu = bag.topics.find((t) => t.type === 'sensor_msgs/msg/Imu');
  const params = { ...JSON.parse(fs.readFileSync(paramsPath, 'utf8')), imu_acceleration_unit: 'auto',
    lidar_topic: lidar.name, imu_topic: imu.name, base_frame: 'velodyne', 'lidar_timestamps.force_relative': true };
  if (!M.ccall('slam_create', 'number', ['string'], [JSON.stringify(params)])) throw new Error('slam_create failed');
  const fields = M.UTF8ToString(M._velodyne_fields_json());
  const imuPtr = M._malloc(48);
  let model = null;
  const bins = [];
  const hex = [];
  const poses = [];
  const take = () => {
    for (let i = 0; i < M._slam_output_count(); i++) {
      const p = M._slam_output_pose(i) / 8;
      poses.push(Array.from(M.HEAPF64.subarray(p, p + 4)));
    }
    M._slam_clear_outputs();
  };
  let points = 0;
  for (const m of bag.messages([lidar.id, imu.id])) {
    if (m.topicId === imu.id) {
      const s = Rosbag2.decodeImu(m.data, m.encoding);
      M.HEAPF64.set(s.values, imuPtr / 8);
      M._slam_add_imu(s.sec, s.nsec, imuPtr);
      take();
      continue;
    }
    const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
    if (!model) {
      model = c.velodyne.model;
      if (!M.ccall('velodyne_create', 'number', ['string', 'string', 'number', 'number', 'number', 'number'],
        [JSON.stringify(calibrations[model]), model, 0.9, 200.0, 0.0, 2 * Math.PI])) throw new Error('velodyne_create failed');
    }
    const ptr = M._malloc(c.velodyne.packets.length);
    M.HEAPU8.set(c.velodyne.packets, ptr);
    const n = M._velodyne_decode(c.sec, c.nsec, c.velodyne.count, ptr);
    M._free(ptr);
    points += n;
    if (nativeOut || compare) {
      const head = Buffer.alloc(12);
      head.writeInt32LE(c.sec, 0);
      head.writeUInt32LE(c.nsec, 4);
      head.writeUInt32LE(c.velodyne.count, 8);
      bins.push(head, Buffer.from(c.velodyne.packets));
      hex.push(`${n} ${Buffer.from(M.HEAPU8.subarray(M._velodyne_cloud(), M._velodyne_cloud() + n * 22)).toString('hex')}`);
    }
    M.ccall('slam_add_cloud', 'number', ['number', 'number', 'number', 'number', 'number', 'number', 'number', 'string'],
      [c.sec, c.nsec, n, 1, 22, M._velodyne_cloud(), n * 22, fields]);
    take();
  }
  if (nativeOut) {
    fs.writeFileSync(path.join(nativeOut, 'scans.bin'), Buffer.concat(bins));
    fs.writeFileSync(path.join(nativeOut, 'wasm.txt'), hex.join('\n') + '\n');
  }
  if (compare) {
    const native = fs.readFileSync(compare, 'utf8').split('\n').filter((l) => l);
    if (native.length !== hex.length) throw new Error(`${native.length} native scans, ${hex.length} WebAssembly`);
    let maxXyz = 0;
    let total = 0;
    native.forEach((line, k) => {
      const [na, ha = ''] = line.split(' ');
      const [nb, hb = ''] = hex[k].split(' ');
      if (na !== nb) throw new Error(`scan ${k}: ${na} native points, ${nb} WebAssembly`);
      const a = Buffer.from(ha, 'hex');
      const b = Buffer.from(hb, 'hex');
      for (let i = 0; i < Number(na); i++, total++) {
        for (let f = 0; f < 3; f++) maxXyz = Math.max(maxXyz, Math.abs(a.readFloatLE(i * 22 + f * 4) - b.readFloatLE(i * 22 + f * 4)));
        if (a.compare(b, i * 22 + 12, i * 22 + 22, i * 22 + 12, i * 22 + 22) !== 0) throw new Error(`scan ${k} point ${i}: intensity, ring or time differ`);
      }
    });
    console.log(`decoding matches the native build: ${total} points, x/y/z within ${maxXyz.toExponential(2)} m, rings/intensities/times identical`);
    if (maxXyz > 1e-5) process.exit(1);
  }
  // The trajectory against the clip's reference, at matching times.
  const ref = fs.readFileSync(referencePath, 'utf8').split('\n').filter((l) => l.trim()).map((l) => l.split(/\s+/).map(Number));
  let worst = 0;
  let matched = 0;
  for (const [t, x, y, z] of poses) {
    const r = ref.find((row) => Math.abs(row[0] - t) < 0.02);
    if (!r) continue;
    worst = Math.max(worst, Math.hypot(x - r[1], y - r[2], z - r[3]));
    matched += 1;
  }
  console.log(`model ${model}: ${points} points decoded, ${poses.length} poses, ${matched} matched to the reference, max error ${worst.toFixed(3)} m`);
  if (model !== 'VLP16' || matched < 80 || worst > MAX_ERROR_M) {
    console.error(`expected VLP16, >= 80 matched poses within ${MAX_ERROR_M} m`);
    process.exit(1);
  }
})().catch((e) => {
  console.error(e);
  process.exit(1);
});
