// Reads a rosbag2 with the page's reader (docs/demo/rosbag2_reader.js) in Node.js and prints its
// topics, message counts and the first decoded Imu and PointCloud2, as JSON. Accepts the bag's
// .zip, its .db3 / .mcap file, or the bag directory. A deflated zip entry is inflated to a
// temporary file first, as the page inflates it into the browser's private file system.
//
//   node web/rosbag2_reader_check.js BAG [--iterate] [--expect-status STATUS] [--expect-sensor ID]
//
// The report includes the browser doctor's findings (docs/demo/bag_doctor.js). --iterate also
// reads every PointCloud2 and Imu message and reports how many decoded; --expect-status exits 1
// unless the doctor's status is STATUS (ready, ready_with_warnings or action_required);
// --expect-sensor exits 1 unless the page's sensor guess (docs/demo/sensor_presets.js) is ID.
'use strict';
const fs = require('fs');
const os = require('os');
const path = require('path');
const zlib = require('zlib');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');
const BagDoctor = require('../docs/demo/bag_doctor.js');
const SensorPresets = require('../docs/demo/sensor_presets.js');

// Read through the page's block cache (Rosbag2.blockCache), as the browser reads a File.
function fileSource(file) {
  const fd = fs.openSync(file, 'r');
  return Rosbag2.blockCache({
    size: fs.fstatSync(fd).size,
    readAt(offset, length) {
      const out = Buffer.alloc(length);
      fs.readSync(fd, out, 0, length, offset);
      return new Uint8Array(out.buffer, out.byteOffset, length);
    },
  });
}

async function storageSource(bag) {
  if (fs.statSync(bag).isDirectory()) {
    const name = fs.readdirSync(bag).find((f) => f.endsWith('.db3') || f.endsWith('.mcap'));
    if (!name) throw new Error('no .db3 or .mcap in the directory');
    return { source: fileSource(path.join(bag, name)), name };
  }
  if (!bag.endsWith('.zip')) return { source: fileSource(bag), name: path.basename(bag) };
  const zip = fileSource(bag);
  const entry = Rosbag2.zipEntries(zip).find((e) => e.name.endsWith('.db3') || e.name.endsWith('.mcap'));
  if (!entry) throw new Error('no .db3 or .mcap in the zip');
  if (entry.method === 0) return { source: Rosbag2.storedEntrySource(zip, entry), name: entry.name };
  if (entry.method !== 8) throw new Error(`zip compression method ${entry.method} is not supported`);
  const tmp = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'rosbag2-')), path.basename(entry.name));
  await new Promise((resolve, reject) => {
    fs.createReadStream(bag, { start: entry.dataOffset, end: entry.dataOffset + entry.compressedSize - 1 })
      .pipe(zlib.createInflateRaw()).pipe(fs.createWriteStream(tmp)).on('finish', resolve).on('error', reject);
  });
  return { source: fileSource(tmp), name: entry.name };
}

(async () => {
  const args = process.argv.slice(2);
  const statusAt = args.indexOf('--expect-status');
  const expectStatus = statusAt >= 0 ? args.splice(statusAt, 2)[1] : null;
  const sensorAt = args.indexOf('--expect-sensor');
  const expectSensor = sensorAt >= 0 ? args.splice(sensorAt, 2)[1] : null;
  const [bag, flag] = args;
  if (!bag) {
    console.error('usage: node web/rosbag2_reader_check.js BAG [--iterate]');
    process.exit(2);
  }
  const { source, name } = await storageSource(bag);
  const reader = Rosbag2.openStorage(source, name);
  const lidar = reader.topics.find((t) => Rosbag2.CLOUD_TYPES.includes(t.type));
  const imu = reader.topics.find((t) => t.type === 'sensor_msgs/msg/Imu');
  const report = { format: reader.format, topics: reader.topics };
  const doctor = BagDoctor.diagnose(reader, Rosbag2);
  report.doctor = { status: doctor.status, findings: doctor.findings, summary: doctor.summary };
  report.sensor = SensorPresets.guess(doctor.summary);
  for (const m of lidar ? reader.messages([lidar.id]) : []) {
    const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
    report.first_cloud = { sec: c.sec, nsec: c.nsec, frameId: c.frameId, width: c.width,
      height: c.height, pointStep: c.pointStep, fields: c.fields, bytes: c.data.length };
    break;
  }
  for (const m of imu ? reader.messages([imu.id]) : []) {
    report.first_imu = Rosbag2.decodeImu(m.data, m.encoding);
    break;
  }
  if (flag === '--iterate' && lidar && imu) {
    const seen = { lidar: 0, imu: 0, points: 0 };
    let last = -Infinity;
    let backwards = 0;
    for (const m of reader.messages([lidar.id, imu.id])) {
      if (m.topicId === lidar.id) {
        const c = Rosbag2.decodeCloud(lidar.type, m.data, m.encoding);
        seen.lidar += 1;
        seen.points += c.width * c.height;
      } else {
        Rosbag2.decodeImu(m.data, m.encoding);
        seen.imu += 1;
      }
      if (m.timestamp < last) backwards += 1;
      last = m.timestamp;
    }
    report.iterated = { ...seen, receive_time_backwards: backwards };
  }
  console.log(JSON.stringify(report, null, 1));
  if (expectStatus && doctor.status !== expectStatus) {
    console.error(`doctor status ${doctor.status}, expected ${expectStatus}`);
    process.exit(1);
  }
  if (expectSensor && report.sensor.id !== expectSensor) {
    console.error(`sensor guess ${report.sensor.id}, expected ${expectSensor}`);
    process.exit(1);
  }
})().catch((e) => { console.error(e); process.exit(1); });
