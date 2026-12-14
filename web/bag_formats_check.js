// Checks that every bag format the page reads decodes to the same data: web/make_test_bag.py writes
// the same scans and IMU samples as rosbag2 SQLite (test_sqlite3, the reference: PointCloud2 with
// an absolute float64 "timestamp"), MCAP, Livox CustomMsg (uint32 offset_time from the header
// stamp), and ROS 1 .bag with bzip2 / LZ4 chunks and with livox_ros_driver CustomMsg
// (docs/demo/ros1_bag.js). For each, every point's x, y, z and absolute time, every IMU sample and
// every header stamp and frame must be identical.
//
//   node web/bag_formats_check.js BAGS_DIR
'use strict';
const fs = require('fs');
const path = require('path');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');

const dir = process.argv[2];
if (!dir) {
  console.error('usage: node web/bag_formats_check.js BAGS_DIR');
  process.exit(2);
}
function open(name) {
  let file = path.join(dir, name);
  if (fs.statSync(file).isDirectory()) file = path.join(file, fs.readdirSync(file).find((f) => /\.(db3|mcap)$/.test(f)));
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
// Every scan as { stamp, frame, xyz, times (absolute ns) } and every IMU sample as
// { stamp, frame, values }.
function read(name) {
  const bag = open(name);
  const lidar = bag.topics.find((t) => Rosbag2.CLOUD_TYPES.includes(t.type));
  const imu = bag.topics.find((t) => t.type === 'sensor_msgs/msg/Imu');
  const scans = [];
  const imus = [];
  for (const m of bag.messages([lidar.id, imu.id])) {
    if (m.topicId === imu.id) {
      const s = Rosbag2.decodeImu(m.data, m.encoding);
      imus.push({ stamp: [s.sec, s.nsec], frame: s.frameId, values: s.values });
      continue;
    }
    const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
    const dv = new DataView(c.data.buffer, c.data.byteOffset, c.data.byteLength);
    const f = Object.fromEntries(c.fields.map((x) => [x.name, x]));
    const n = c.width * c.height;
    const xyz = new Float32Array(n * 3);
    const times = new Float64Array(n);
    const header = BigInt(c.sec) * 1000000000n + BigInt(c.nsec);
    for (let i = 0; i < n; i++) {
      const at = i * c.pointStep;
      for (let k = 0; k < 3; k++) xyz[i * 3 + k] = dv.getFloat32(at + f['xyz'[k]].offset, true);
      times[i] = f.timestamp ? dv.getFloat64(at + f.timestamp.offset, true) :
        Number(header + BigInt(dv.getUint32(at + f.offset_time.offset, true)));
    }
    scans.push({ stamp: [c.sec, c.nsec], frame: c.frameId, xyz, times });
  }
  return { format: bag.format, scans, imus };
}

const ref = read('test_sqlite3');
let failures = 0;
for (const name of ['test_mcap', 'test_livox', 'test_ros1_bz2.bag', 'test_ros1_lz4.bag', 'test_ros1_livox.bag']) {
  const got = read(name);
  const problems = [];
  if (got.scans.length !== ref.scans.length || got.imus.length !== ref.imus.length) {
    problems.push(`${got.scans.length} scans / ${got.imus.length} IMU, expected ${ref.scans.length} / ${ref.imus.length}`);
  }
  let points = 0;
  got.scans.forEach((s, k) => {
    const r = ref.scans[k];
    if (!r) return;
    if (s.stamp.join() !== r.stamp.join() || s.frame !== r.frame) problems.push(`scan ${k} header`);
    if (s.xyz.length !== r.xyz.length || s.xyz.some((v, i) => v !== r.xyz[i])) problems.push(`scan ${k} points`);
    if (s.times.some((v, i) => v !== r.times[i])) problems.push(`scan ${k} times`);
    points += s.times.length;
  });
  got.imus.forEach((s, k) => {
    const r = ref.imus[k];
    if (r && (s.stamp.join() !== r.stamp.join() || s.frame !== r.frame || s.values.some((v, i) => v !== r.values[i]))) {
      problems.push(`IMU ${k}`);
    }
  });
  if (problems.length) {
    failures += 1;
    console.error(`FAIL ${name}: ${problems.slice(0, 5).join('; ')}`);
  } else {
    console.log(`${name} (${got.format}): ${got.scans.length} scans, ${points} points, ${got.imus.length} IMU samples identical`);
  }
}
process.exit(failures ? 1 : 0);
