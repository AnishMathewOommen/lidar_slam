// Checks that an Ouster bag's own calibration (/ouster/metadata, read by the doctor:
// docs/demo/bag_doctor.js and sensor_presets.js ousterExtrinsics) is what makes it map:
// web/make_test_bag.py's test_ouster has its cloud in os_lidar, which ouster-ros turns 180 deg
// about z from the IMU. The WebAssembly odometry must follow the clip's reference trajectory
// with the extrinsics from the metadata: within EXACT_M with the default parameters (the
// conversion itself), within PAGE_M as the page runs it (the Ouster preset, whose 1.5 m voxels
// are coarser than this MID-360-derived data likes), and fail (beyond 1 m) without them.
//
//   node web/ouster_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR REFERENCE.tum
'use strict';
const fs = require('fs');
const path = require('path');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');
const BagDoctor = require('../docs/demo/bag_doctor.js');
const SensorPresets = require('../docs/demo/sensor_presets.js');

const EXACT_M = 0.15;
const PAGE_M = 0.5;
const [modulePath, paramsPath, bagsDir, referencePath] = process.argv.slice(2);
if (!referencePath) {
  console.error('usage: node web/ouster_check.js SLAM_WEB_NODE.js PARAMS.json BAGS_DIR REFERENCE.tum');
  process.exit(2);
}
const dir = path.join(bagsDir, 'test_ouster');
const file = path.join(dir, fs.readdirSync(dir).find((f) => f.endsWith('.db3')));
const fd = fs.openSync(file, 'r');
const bag = Rosbag2.openStorage(Rosbag2.blockCache({
  size: fs.fstatSync(fd).size,
  readAt(o, l) {
    const b = Buffer.alloc(l);
    fs.readSync(fd, b, 0, l, o);
    return new Uint8Array(b.buffer, b.byteOffset, l);
  },
}), path.basename(file));
const reference = fs.readFileSync(referencePath, 'utf8').split('\n').filter((l) => l.trim()).map((l) => l.split(/\s+/).map(Number));

async function maxError(params) {
  const M = await require(path.resolve(modulePath))();
  if (!M.ccall('slam_create', 'number', ['string'], [JSON.stringify(params)])) throw new Error('slam_create failed');
  const lidar = bag.topics.find((t) => t.type === 'sensor_msgs/msg/PointCloud2');
  const imu = bag.topics.find((t) => t.type === 'sensor_msgs/msg/Imu');
  const imuPtr = M._malloc(48);
  let cap = 0;
  let ptr = 0;
  const poses = [];
  const take = () => {
    for (let i = 0; i < M._slam_output_count(); i++) {
      const p = M._slam_output_pose(i) / 8;
      poses.push(Array.from(M.HEAPF64.subarray(p, p + 4)));
    }
    M._slam_clear_outputs();
  };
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
  let worst = 0;
  let matched = 0;
  for (const [t, x, y, z] of poses) {
    const r = reference.find((row) => Math.abs(row[0] - t) < 0.02);
    if (!r) continue;
    worst = Math.max(worst, Math.hypot(x - r[1], y - r[2], z - r[3]));
    matched += 1;
  }
  return { worst, matched, poses: poses.length };
}

(async () => {
  const report = BagDoctor.diagnose(bag, Rosbag2);
  const extrinsics = report.summary.extrinsics;
  const guess = SensorPresets.guess(report.summary).id;
  if (!extrinsics || guess !== 'ouster' || report.status !== 'ready') {
    throw new Error(`doctor: status ${report.status}, sensor ${guess}, extrinsics ${JSON.stringify(extrinsics)}`);
  }
  const base = { ...JSON.parse(fs.readFileSync(paramsPath, 'utf8')), imu_acceleration_unit: 'auto',
    lidar_topic: '/ouster/points', imu_topic: '/ouster/imu', base_frame: 'os_lidar' };
  const withExtrinsics = (params) => ({ ...params, extrinsic_lidar2base_quat_xyzw_xyz: extrinsics.lidar,
    extrinsic_imu2base_quat_xyzw_xyz: extrinsics.imu, base_frame: extrinsics.base });
  const exact = await maxError(withExtrinsics(base));
  const page = await maxError(withExtrinsics(SensorPresets.paramsFor('ouster', base)));
  const without = await maxError(base);
  console.log(`max error: ${exact.worst.toFixed(3)} m with the metadata extrinsics, ${page.worst.toFixed(3)} m as the page ` +
    `runs it (Ouster preset), ${without.worst.toFixed(3)} m without them (${exact.poses} poses)`);
  if (exact.matched < 80 || exact.worst > EXACT_M || page.worst > PAGE_M || without.worst <= 1.0) {
    console.error(`expected <= ${EXACT_M} m, <= ${PAGE_M} m as the page runs it, and > 1 m without the extrinsics`);
    process.exit(1);
  }
  console.log('Ouster metadata OK');
})().catch((e) => {
  console.error(e);
  process.exit(1);
});
