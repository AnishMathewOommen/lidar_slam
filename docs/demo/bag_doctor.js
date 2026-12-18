// The browser's `lidarslam-map doctor`: read-only checks of a rosbag2 before mapping it, in the
// spirit of scripts/preflight_autoware_map_bag.py (the RKO-LIO input contract: a PointCloud2 with
// float32 x/y/z and a per-point time field, an Imu, header times in order). Each finding has a
// status (pass, warn, fail), a code, a message and what to do next in technical English, and the
// values behind them (params), from which the page writes its plain-language text in each language
// (i18n.js).
//
//   BagDoctor.diagnose(reader, Rosbag2) -> { status, findings, lidar, imu, gnss, summary }
//
// A sensor_msgs/msg/NavSatFix topic is optional: with a usable fix the page places the map on the
// globe (georef.js) and the Autoware map gets a LocalCartesian origin.
/* exported BagDoctor */
'use strict';

const BagDoctor = (() => {
  const POINTCLOUD2 = 'sensor_msgs/msg/PointCloud2';
  const IMU = 'sensor_msgs/msg/Imu';
  const NAVSATFIX = 'sensor_msgs/msg/NavSatFix';
  const SAMPLE_FIXES = 50;
  const TIME_FIELDS = ['t', 'timestamp', 'time', 'stamps', 'offset_time'];
  const TIME_TYPES = { 6: 'UINT32', 7: 'FLOAT32', 8: 'FLOAT64' };
  const FLOAT32 = 7;
  const SAMPLE_CLOUDS = 50;
  const SAMPLE_IMU = 2000;

  const finding = (status, code, message, next = '', params = {}) => ({ status, code, message, next, params });
  const best = (topics, type) => topics.filter((t) => t.type === type)
    .sort((a, b) => (b.count || 0) - (a.count || 0))[0] || null;
  const rate = (stamps) => {
    if (stamps.length < 2) return null;
    const span = stamps[stamps.length - 1] - stamps[0];
    return span > 0 ? (stamps.length - 1) / span : null;
  };

  function diagnose(reader, Rosbag2, choice = {}) {
    const findings = [];
    const topics = reader.topics;
    findings.push(finding('pass', 'storage_readable',
      `${({ mcap: 'MCAP', ros1: 'ROS 1 .bag' })[reader.format] || 'SQLite (.db3)'} storage with ${topics.length} topics.`, '',
      { format: reader.format, topics: topics.length }));

    // PointCloud2, or the Livox driver's CustomMsg (read as one, rosbag2_reader.js).
    const cloudTypes = Rosbag2.CLOUD_TYPES || [POINTCLOUD2];
    const clouds = topics.filter((t) => cloudTypes.includes(t.type));
    const imus = topics.filter((t) => t.type === IMU);
    const lidar = (choice.lidarId !== undefined && topics.find((t) => t.id === choice.lidarId)) ||
      clouds.slice().sort((a, b) => (b.count || 0) - (a.count || 0))[0] || null;
    const imu = (choice.imuId !== undefined && topics.find((t) => t.id === choice.imuId)) || best(topics, IMU);
    if (!lidar) {
      const other = topics.filter((t) => /Livox|Velodyne|Ouster|PointCloud|Scan/i.test(t.type)).map((t) => `${t.name} (${t.type})`);
      findings.push(finding('fail', 'pointcloud_topic_missing',
        'No sensor_msgs/msg/PointCloud2 or Livox CustomMsg topic.' + (other.length ? ` Found ${other.join(', ')}.` : ''),
        'Record the LiDAR as sensor_msgs/msg/PointCloud2 or livox_ros_driver2/msg/CustomMsg, or use the ROS 2 packages for packet bags.',
        { other: other.join(', ') }));
    } else {
      const velodyne = /VelodyneScan$/.test(lidar.type);
      const livox = lidar.type !== POINTCLOUD2 && !velodyne;
      findings.push(finding('pass', 'pointcloud_topic',
        `LiDAR: ${lidar.name}` + (livox ? ` (${lidar.type}, read as PointCloud2)` : '') +
        (velodyne ? ` (${lidar.type}: packets decoded as velodyne_pointcloud does)` : '') +
        (lidar.count !== undefined ? `, ${lidar.count} messages` : '') +
        (clouds.length > 1 ? ` (${clouds.length} LiDAR topics; choose another below)` : '') + '.', '',
        { topic: lidar.name, count: lidar.count, choices: clouds.length, livox, velodyne }));
    }
    if (!imu) {
      findings.push(finding('fail', 'imu_topic_missing',
        'No sensor_msgs/msg/Imu topic. RKO-LIO, the odometry here, needs an IMU.',
        'Record a sensor_msgs/msg/Imu topic with the LiDAR (most LiDARs with a built-in IMU publish one), then try again.',
        {}));
    } else {
      findings.push(finding('pass', 'imu_topic',
        `IMU: ${imu.name}` + (imu.count !== undefined ? `, ${imu.count} messages` : '') +
        (imus.length > 1 ? ` (${imus.length} Imu topics; choose another below)` : '') + '.', '',
        { topic: imu.name, count: imu.count, choices: imus.length }));
    }

    const gnss = (choice.gnssId !== undefined && topics.find((t) => t.id === choice.gnssId)) || best(topics, NAVSATFIX);
    const summary = { lidarTopic: lidar && lidar.name, lidarType: lidar && lidar.type, imuTopic: imu && imu.name, gnssTopic: gnss && gnss.name };
    if (gnss) checkGnss(reader, Rosbag2, gnss, findings, summary);
    if (!lidar || !imu) return finish(findings, lidar, imu, summary, gnss);

    // A sample from the start of the bag: the first clouds and IMU samples.
    const cloudStamps = [];
    const imuStamps = [];
    let firstCloud = null;
    let firstImu = null;
    let points = 0;
    let backwardsCloud = 0;
    let backwardsImu = 0;
    let accel = [];
    let decodeError = null;
    try {
      for (const m of reader.messages([lidar.id, imu.id])) {
        if (m.topicId === lidar.id) {
          if (cloudStamps.length >= SAMPLE_CLOUDS) { if (imuStamps.length >= SAMPLE_IMU) break; continue; }
          const c = Rosbag2.decodeCloud ? Rosbag2.decodeCloud(lidar.type, m.data, m.encoding) : Rosbag2.decodePointCloud2(m.data);
          if (!firstCloud) firstCloud = c;
          const t = c.sec + c.nsec * 1e-9;
          if (cloudStamps.length && t < cloudStamps[cloudStamps.length - 1]) backwardsCloud += 1;
          cloudStamps.push(t);
          points += c.width * c.height;
        } else {
          if (imuStamps.length >= SAMPLE_IMU) { if (cloudStamps.length >= SAMPLE_CLOUDS) break; continue; }
          const s = Rosbag2.decodeImu(m.data, m.encoding);
          if (!firstImu) firstImu = s;
          const t = s.sec + s.nsec * 1e-9;
          if (imuStamps.length && t < imuStamps[imuStamps.length - 1]) backwardsImu += 1;
          imuStamps.push(t);
          if (accel.length < 200) accel.push(Math.hypot(s.values[0], s.values[1], s.values[2]));
        }
      }
    } catch (e) {
      decodeError = String(e && e.message || e);
    }
    if (decodeError || !firstCloud || !firstImu) {
      findings.push(finding('fail', 'messages_unreadable',
        `The ${!firstCloud ? 'LiDAR' : 'IMU'} messages could not be read` + (decodeError ? `: ${decodeError}` : '.'),
        'Check the bag with `ros2 bag info`; re-record or repair it, then try again.',
        { which: !firstCloud ? 'lidar' : 'imu', error: decodeError || '' }));
      return finish(findings, lidar, imu, summary, gnss);
    }

    // The PointCloud2 fields RKO-LIO reads.
    const byName = Object.fromEntries(firstCloud.fields.map((f) => [f.name, f]));
    const badXyz = ['x', 'y', 'z'].filter((n) => !byName[n] || byName[n].datatype !== FLOAT32 || byName[n].count <= 0);
    if (badXyz.length) {
      findings.push(finding('fail', 'pointcloud_xyz_fields',
        `The cloud needs float32 x, y, z fields; invalid or missing: ${badXyz.join(', ')}.`,
        'Re-publish the cloud with float32 x/y/z (most drivers have an option for it).',
        { fields: badXyz.join(', ') }));
    }
    const timeField = TIME_FIELDS.map((n) => byName[n]).find((f) => f && TIME_TYPES[f.datatype] && f.count > 0);
    if (timeField) {
      findings.push(finding('pass', 'pointcloud_timestamp_field',
        `Per-point time field "${timeField.name}" (${TIME_TYPES[timeField.datatype]}) for deskewing.`, '',
        { field: timeField.name, type: TIME_TYPES[timeField.datatype] }));
    } else {
      findings.push(finding('fail', 'pointcloud_timestamp_field_missing',
        `No per-point time field (one of ${TIME_FIELDS.join(', ')}, UINT32/FLOAT32/FLOAT64); fields: ` +
        `${firstCloud.fields.map((f) => f.name).join(', ')}.`,
        'Enable per-point timestamps in the LiDAR driver (Livox: xfer_format 0, timestamp; Ouster: t; Velodyne: time), then re-record.',
        { fields: firstCloud.fields.map((f) => f.name).join(', ') }));
    }
    if (firstCloud.isBigEndian) {
      findings.push(finding('fail', 'pointcloud_big_endian', 'The cloud is big-endian; the page reads little-endian clouds.',
        'Convert the bag to little-endian PointCloud2.', {}));
    }

    // Rates and order of the header times.
    const lidarHz = rate(cloudStamps);
    const imuHz = rate(imuStamps);
    const perScan = Math.round(points / cloudStamps.length);
    // Faster scans whose points count nanoseconds from the header (uint32 offset_time or t) are
    // joined into 0.1 s ones before the odometry (scan_merge.js, slam_worker.js).
    const joinable = !!(timeField && ['offset_time', 't'].includes(timeField.name) && timeField.datatype === 6);
    const joined = lidarHz > 30 && joinable ? Math.round(lidarHz / 10) : 0;
    const rateOk = lidarHz && lidarHz >= 5 && (lidarHz <= 30 || joined > 1);
    findings.push(finding(rateOk ? 'pass' : 'warn', 'lidar_rate',
      `LiDAR ${lidarHz ? lidarHz.toFixed(1) + ' Hz' : 'rate unknown'}, ${perScan.toLocaleString()} points per scan, frame "${firstCloud.frameId}".` +
      (joined > 1 ? ` Joined ${joined} at a time into 0.1 s scans for the odometry.` : ''),
      rateOk ? '' : 'RKO-LIO expects about 10 Hz scans; mapping may still work.',
      { hz: lidarHz, points: perScan, frame: firstCloud.frameId, joined }));
    findings.push(finding(imuHz && imuHz >= 50 ? 'pass' : 'warn', 'imu_rate',
      `IMU ${imuHz ? imuHz.toFixed(0) + ' Hz' : 'rate unknown'}, frame "${firstImu.frameId}".`,
      imuHz && imuHz >= 50 ? '' : 'A slow IMU (< 50 Hz) weakens deskewing and odometry.',
      { hz: imuHz, frame: firstImu.frameId }));
    if (backwardsCloud || backwardsImu) {
      findings.push(finding('warn', 'timestamp_order',
        `Header times go backwards in the first ${cloudStamps.length} clouds / ${imuStamps.length} IMU samples (${backwardsCloud} / ${backwardsImu} times).`,
        'Check the drivers\' clocks; out-of-order data can break the odometry.',
        { clouds: cloudStamps.length, imus: imuStamps.length, backwardsCloud, backwardsImu }));
    } else {
      findings.push(finding('pass', 'timestamp_order', 'Header times are in order at the start of the bag.', '', {}));
    }
    const lag = Math.abs(cloudStamps[0] - imuStamps[0]);
    if (lag > 1.0) {
      findings.push(finding('warn', 'lidar_imu_time_offset',
        `The first LiDAR and IMU header times are ${lag.toFixed(1)} s apart.`,
        'The LiDAR and IMU should share a clock (e.g. PTP or the driver\'s time sync).',
        { seconds: lag }));
    }
    accel.sort((a, b) => a - b);
    const medianAccel = accel[Math.floor(accel.length / 2)];
    if (medianAccel < 0.5 * 9.80665) {
      findings.push(finding('pass', 'imu_acceleration_unit',
        `IMU accelerations are in g (|a| ≈ ${medianAccel.toFixed(2)}); the odometry converts them (imu_acceleration_unit: auto).`, '',
        { magnitude: medianAccel }));
    }
    // An Ouster driver's metadata (/ouster/metadata): the sensor's factory LiDAR and IMU extrinsics.
    const presets = typeof SensorPresets !== 'undefined' ? SensorPresets :
      (typeof require === 'function' ? require('./sensor_presets.js') : null);
    const metadataTopic = topics.find((t) => t.type === 'std_msgs/msg/String' && /metadata$/.test(t.name));
    let extrinsics = null;
    if (metadataTopic && presets && Rosbag2.decodeString) {
      try {
        for (const m of reader.messages([metadataTopic.id])) {
          extrinsics = presets.ousterExtrinsics(Rosbag2.decodeString(m.data, m.encoding), firstCloud.frameId, firstImu.frameId);
          break;
        }
      } catch (e) {
        extrinsics = null;
      }
      if (extrinsics) {
        findings.push(finding('pass', 'ouster_metadata',
          `Ouster calibration in ${metadataTopic.name}: LiDAR and IMU extrinsics about ${extrinsics.base} filled in ` +
          `(LiDAR ${JSON.stringify(extrinsics.lidar)}, IMU ${JSON.stringify(extrinsics.imu)}).`, '',
          { topic: metadataTopic.name }));
        summary.extrinsics = extrinsics;
      }
    }
    if (firstCloud.frameId !== firstImu.frameId && !extrinsics) {
      findings.push(finding('warn', 'lidar_imu_frames',
        `The LiDAR ("${firstCloud.frameId}") and IMU ("${firstImu.frameId}") frames differ; the odometry assumes they coincide unless you give their extrinsics.`,
        'Set extrinsic_lidar2base_quat_xyzw_xyz and extrinsic_imu2base_quat_xyzw_xyz under Advanced (as in ros/lidarslam/param/rko_lio_*.yaml).',
        { lidar: firstCloud.frameId, imu: firstImu.frameId }));
    }
    Object.assign(summary, {
      lidarHz, imuHz, pointsPerScan: perScan, lidarFrame: firstCloud.frameId, imuFrame: firstImu.frameId,
      scans: lidar.count, durationS: lidar.count && lidarHz ? lidar.count / lidarHz : null,
      timeField: timeField && timeField.name, fields: firstCloud.fields.map((f) => f.name),
    });
    return finish(findings, lidar, imu, summary, gnss);
  }

  // The first fixes of the GNSS topic: is there a usable one (status >= 0, a real position)?
  function checkGnss(reader, Rosbag2, gnss, findings, summary) {
    let seen = 0;
    let first = null;
    try {
      for (const m of reader.messages([gnss.id])) {
        const f = Rosbag2.decodeNavSatFix(m.data, m.encoding);
        seen += 1;
        if (f.status >= 0 && usableFix(f.latitude, f.longitude, f.altitude)) { first = f; break; }
        if (seen >= SAMPLE_FIXES) break;
      }
    } catch (e) {
      seen = -1;
    }
    if (first) {
      findings.push(finding('pass', 'gnss_topic',
        `GNSS: ${gnss.name}` + (gnss.count !== undefined ? `, ${gnss.count} fixes` : '') +
        `, first fix ${first.latitude.toFixed(6)}, ${first.longitude.toFixed(6)}; the map will be placed at these coordinates.`, '',
        { topic: gnss.name, count: gnss.count, latitude: first.latitude, longitude: first.longitude }));
      summary.gnssFirstFix = { latitude: first.latitude, longitude: first.longitude, altitude: first.altitude };
    } else {
      findings.push(finding('warn', 'gnss_no_fix',
        `GNSS: ${gnss.name} has no usable fix in its first ${Math.max(seen, 0)} messages` +
        (seen < 0 ? ' (they could not be read)' : '') + '; the map will be saved without a position on the globe.',
        'Record the GNSS once it has a fix (status >= 0) to get a georeferenced map.',
        { topic: gnss.name, sampled: Math.max(seen, 0) }));
    }
  }
  // As graph_based_slam's isUsableGeodeticFix (gnss_geometry.hpp).
  function usableFix(lat, lon, alt) {
    if (!Number.isFinite(lat) || !Number.isFinite(lon) || !Number.isFinite(alt)) return false;
    if (lat < -90 || lat > 90 || lon < -180 || lon > 180) return false;
    return Math.abs(lat) >= 1e-6 || Math.abs(lon) >= 1e-6;
  }

  function finish(findings, lidar, imu, summary, gnss = null) {
    const status = findings.some((f) => f.status === 'fail') ? 'action_required' :
      findings.some((f) => f.status === 'warn') ? 'ready_with_warnings' : 'ready';
    return { status, findings, lidar, imu, gnss, summary };
  }

  return { diagnose, usableFix };
})();

if (typeof module !== 'undefined') module.exports = BagDoctor;
