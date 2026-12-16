// Checks the browser's sensor presets (docs/demo/sensor_presets.js) against the RKO-LIO parameter
// files they come from (ros/lidarslam/param/*.yaml): every value a preset sets must equal the file's,
// and the sensor guess must pick the expected preset for typical driver frames and fields.
//
//   node web/sensor_presets_check.js
'use strict';
const fs = require('fs');
const path = require('path');
const SensorPresets = require('../docs/demo/sensor_presets.js');

const root = path.join(__dirname, '..');
// The flat `key: value` YAML of ros/lidarslam/param/rko_lio_*.yaml (values are JSON scalars or lists).
function readYaml(file) {
  const out = {};
  for (const line of fs.readFileSync(path.join(root, file), 'utf8').split('\n')) {
    const m = /^([A-Za-z0-9_.]+):\s*(.+?)\s*$/.exec(line.replace(/#.*$/, ''));
    if (!m) continue;
    try { out[m[1]] = JSON.parse(m[2]); } catch (e) { out[m[1]] = m[2]; }
  }
  return out;
}

let failures = 0;
const fail = (msg) => { console.error(`FAIL ${msg}`); failures += 1; };
for (const preset of SensorPresets.PRESETS) {
  const file = preset.source.endsWith('.json') ? null : readYaml(preset.source);
  const base = JSON.parse(fs.readFileSync(path.join(root, 'docs/demo/params.json'), 'utf8'));
  for (const [key, value] of Object.entries(preset.params)) {
    if (!file) { fail(`${preset.id}: sets ${key} but its source is params.json`); continue; }
    if (!(key in file) && JSON.stringify(value) !== JSON.stringify(base[key])) {
      fail(`${preset.id}: ${key} is not in ${preset.source}`);
    } else if (key in file && JSON.stringify(file[key]) !== JSON.stringify(value)) {
      fail(`${preset.id}: ${key} = ${JSON.stringify(value)}, ${preset.source} has ${JSON.stringify(file[key])}`);
    }
  }
  const merged = SensorPresets.paramsFor(preset.id, base);
  for (const key of ['base_frame', 'lidar_topic', 'imu_topic']) {
    if (!(key in merged)) fail(`${preset.id}: paramsFor() drops ${key}`);
  }
}

const cases = [
  [{ lidarFrame: 'livox_frame' }, 'livox_mid360'],
  [{ lidarFrame: 'os_sensor' }, 'ouster'],
  [{ lidarFrame: 'velodyne' }, 'velodyne'],
  [{ lidarFrame: 'pandar' }, 'hesai'],
  [{ lidarFrame: 'lidar', fields: ['x', 'y', 'z', 'intensity', 'tag', 'line', 'offset_time'] }, 'livox_mid360'],
  [{ lidarFrame: 'lidar', fields: ['x', 'y', 'z', 'intensity', 't', 'reflectivity', 'ring', 'ambient', 'range'] }, 'ouster'],
  [{ lidarFrame: 'lidar', fields: ['x', 'y', 'z', 'intensity', 'ring', 'time'] }, 'velodyne'],
  [{ lidarFrame: 'lidar', fields: ['x', 'y', 'z', 'intensity', 'timestamp', 'ring'] }, 'hesai'],
  [{ lidarFrame: 'base_link', fields: ['x', 'y', 'z', 't'] }, 'generic'],
  [null, 'generic'],
  // The LiDAR decides over the IMU's frame, and its message type over names.
  [{ lidarFrame: 'velodyne', imuFrame: 'livox_frame' }, 'velodyne'],
  [{ lidarFrame: 'lidar', imuFrame: 'livox_frame', lidarType: 'velodyne_msgs/msg/VelodyneScan' }, 'velodyne'],
  [{ lidarFrame: 'lidar', lidarType: 'livox_ros_driver2/msg/CustomMsg' }, 'livox_mid360'],
  [{ lidarFrame: 'lidar', imuFrame: 'os_imu' }, 'ouster'],
];
for (const [summary, expected] of cases) {
  const got = SensorPresets.guess(summary).id;
  if (got !== expected) fail(`guess(${JSON.stringify(summary)}) = ${got}, expected ${expected}`);
}
// Ouster metadata -> extrinsics about os_sensor (both metadata layouts; the cloud's frame decides).
{
  const lidar = [-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 36.18, 0, 0, 0, 1];
  const imu = [1, 0, 0, 6.253, 0, 1, 0, -11.775, 0, 0, 1, 7.645, 0, 0, 0, 1];
  const nested = JSON.stringify({ lidar_intrinsics: { lidar_to_sensor_transform: lidar }, imu_intrinsics: { imu_to_sensor_transform: imu } });
  const flat = JSON.stringify({ lidar_to_sensor_transform: lidar, imu_to_sensor_transform: imu });
  const want = [
    [nested, 'os_lidar', 'os_imu', { lidar: [0, 0, 1, 0, 0, 0, 0.03618], imu: [0, 0, 0, 1, 0.006253, -0.011775, 0.007645], base: 'os_sensor' }],
    [flat, 'os_sensor', 'os_imu', { lidar: [0, 0, 0, 1, 0, 0, 0], imu: [0, 0, 0, 1, 0.006253, -0.011775, 0.007645], base: 'os_sensor' }],
    [flat, 'velodyne', 'imu', null],
    ['{}', 'os_lidar', 'os_imu', null],
  ];
  for (const [text, lf, imf, expected] of want) {
    const got = SensorPresets.ousterExtrinsics(text, lf, imf);
    if (JSON.stringify(got) !== JSON.stringify(expected)) fail(`ousterExtrinsics(${lf}, ${imf}) = ${JSON.stringify(got)}`);
  }
}
console.log(failures ? `${failures} failure(s)` : `sensor presets OK (${SensorPresets.PRESETS.length} presets, ${cases.length} guesses)`);
process.exit(failures ? 1 : 0);
