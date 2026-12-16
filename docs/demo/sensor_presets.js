// Sensor presets for an uploaded bag: pick the LiDAR instead of writing the odometry's JSON. Each
// preset is the RKO-LIO parameters of a file in ros/lidarslam/param/ (web/sensor_presets_check.js keeps
// them equal), without the rig-specific extrinsics unless the preset is for that rig. guess() reads
// the doctor's summary (frame ids, PointCloud2 field names, points per scan) and returns the preset
// that most likely fits, with the reason.
//
//   SensorPresets.PRESETS            -> [{ id, source, params }]
//   SensorPresets.paramsFor(id, base) -> the odometry parameters: base, then the preset's values
//   SensorPresets.guess(summary)      -> { id, reason } (reason: frame, fields or default)
/* exported SensorPresets */
'use strict';

const SensorPresets = (() => {
  const IDENTITY = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
  // The spinning-LiDAR settings of ros/lidarslam/param/rko_lio_ntu_viral.yaml (an Ouster OS1-16),
  // without that rig's LiDAR-to-IMU extrinsic.
  const SPINNING = {
    deskew: true,
    voxel_size: 1.5,
    icp_keypoint_voxel_multiplier: 1.5,
    max_points_per_voxel: 20,
    min_range: 1.0,
    max_range: 100.0,
    max_correspondence_distance: 0.5,
    double_downsample: true,
  };
  const PRESETS = [
    {
      id: 'livox_mid360',
      source: 'ros/lidarslam/param/rko_lio_mid360.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: IDENTITY,
        initialization_phase: true,
        samplewise_gyro_prediction: true,
        max_tilt_correction_deg: 1.0,
      },
    },
    {
      id: 'livox_mid360_outdoor',
      source: 'ros/lidarslam/param/rko_lio_mid360_handheld_outdoor.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: IDENTITY,
        initialization_phase: true,
        deskew: true,
        voxel_size: 0.5,
        max_points_per_voxel: 20,
        min_range: 1.0,
        max_range: 100.0,
        max_correspondence_distance: 0.5,
        double_downsample: true,
        gravity_window_alignment: true,
        gravity_window_sec: 40.0,
        gravity_alignment_relevel_map: true,
        max_scan_delta_sec: 3.0,
        min_icp_keypoints: 100,
        samplewise_gyro_prediction: true,
        max_tilt_correction_deg: 1.0,
      },
    },
    {
      id: 'ouster',
      source: 'ros/lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'ntu_viral',
      source: 'ros/lidarslam/param/rko_lio_ntu_viral.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, -0.05, 0.0, 0.055],
        initialization_phase: true,
        ...SPINNING,
        gravity_window_alignment: false,
        samplewise_gyro_deskew: false,
      },
    },
    {
      id: 'velodyne',
      source: 'ros/lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'hesai',
      source: 'ros/lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'generic',
      source: 'docs/demo/params.json',
      params: {},
    },
  ];
  const byId = Object.fromEntries(PRESETS.map((p) => [p.id, p]));

  // The page's parameters for a preset: the demo's base parameters (topics, frame, IMU unit) and
  // then the preset's values. Values the preset does not set keep the odometry's defaults.
  function paramsFor(id, base = {}) {
    const preset = byId[id] || byId.generic;
    return JSON.parse(JSON.stringify({ ...base, ...preset.params }));
  }

  // Which sensor recorded the bag. Frame ids first (drivers name their frames), then the
  // PointCloud2 fields each driver writes, then the default.
  function guess(summary) {
    if (!summary) return { id: 'generic', reason: 'default' };
    // The LiDAR's own message type, then its frame and topic, and only then the IMU's frame (a
    // Velodyne bag can carry a Livox IMU).
    if (/VelodyneScan$/.test(summary.lidarType || '')) return { id: 'velodyne', reason: 'frame' };
    if (/CustomMsg$/.test(summary.lidarType || '')) return { id: 'livox_mid360', reason: 'frame' };
    const byName = (text) => {
      if (/livox|mid.?360|avia/.test(text)) return 'livox_mid360';
      if (/ouster|os_sensor|os_lidar|os_imu|os1|os0|os2/.test(text)) return 'ouster';
      if (/velodyne|vlp|hdl/.test(text)) return 'velodyne';
      if (/hesai|pandar|xt32/.test(text)) return 'hesai';
      return null;
    };
    const named = byName(`${summary.lidarFrame || ''} ${summary.lidarTopic || ''}`.toLowerCase()) ||
      byName((summary.imuFrame || '').toLowerCase());
    if (named) return { id: named, reason: 'frame' };
    const fields = new Set(summary.fields || []);
    if (fields.has('offset_time') || fields.has('line') || fields.has('tag')) return { id: 'livox_mid360', reason: 'fields' };
    if (fields.has('t') && (fields.has('reflectivity') || fields.has('ambient') || fields.has('range'))) {
      return { id: 'ouster', reason: 'fields' };
    }
    if (fields.has('ring') && fields.has('time')) return { id: 'velodyne', reason: 'fields' };
    if (fields.has('ring') && fields.has('timestamp')) return { id: 'hesai', reason: 'fields' };
    return { id: 'generic', reason: 'default' };
  }

  // The LiDAR and IMU extrinsics from an Ouster driver's metadata (the JSON ouster-ros publishes
  // on /ouster/metadata: the sensor's own factory calibration), about the os_sensor frame, as
  // RKO-LIO's extrinsic_*2base_quat_xyzw_xyz. lidar_to_sensor_transform and imu_to_sensor_transform
  // are row-major 4x4 with millimetres, at the top level (older firmware) or under
  // lidar_intrinsics / imu_intrinsics. A cloud in os_sensor needs no LiDAR extrinsic; one in
  // os_lidar gets lidar_to_sensor. Returns null when the frames are not Ouster's or the
  // transforms are missing.
  function ousterExtrinsics(metadataText, lidarFrame, imuFrame) {
    let m;
    try { m = JSON.parse(metadataText); } catch (e) { return null; }
    const lidarT = m.lidar_to_sensor_transform || (m.lidar_intrinsics && m.lidar_intrinsics.lidar_to_sensor_transform);
    const imuT = m.imu_to_sensor_transform || (m.imu_intrinsics && m.imu_intrinsics.imu_to_sensor_transform);
    if (!Array.isArray(lidarT) || lidarT.length !== 16 || !Array.isArray(imuT) || imuT.length !== 16) return null;
    const lidarIn = /os_sensor$/.test(lidarFrame || '') ? 'sensor' : /os_lidar$/.test(lidarFrame || '') ? 'lidar' : null;
    if (!lidarIn || !/os_imu$/.test(imuFrame || '')) return null;
    const identity = [0, 0, 0, 1, 0, 0, 0];
    return {
      lidar: lidarIn === 'sensor' ? identity : quatXyzwXyz(lidarT),
      imu: quatXyzwXyz(imuT),
      base: (lidarFrame || '').replace(/os_lidar$/, 'os_sensor'),
    };
  }
  // Row-major 4x4 (translation in mm) -> [qx, qy, qz, qw, x, y, z] (m).
  function quatXyzwXyz(t) {
    const r = (i, j) => t[i * 4 + j];
    const trace = r(0, 0) + r(1, 1) + r(2, 2);
    let qx, qy, qz, qw;
    if (trace > 0) {
      const s = Math.sqrt(trace + 1) * 2;
      qw = s / 4; qx = (r(2, 1) - r(1, 2)) / s; qy = (r(0, 2) - r(2, 0)) / s; qz = (r(1, 0) - r(0, 1)) / s;
    } else if (r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2)) {
      const s = Math.sqrt(1 + r(0, 0) - r(1, 1) - r(2, 2)) * 2;
      qw = (r(2, 1) - r(1, 2)) / s; qx = s / 4; qy = (r(0, 1) + r(1, 0)) / s; qz = (r(0, 2) + r(2, 0)) / s;
    } else if (r(1, 1) > r(2, 2)) {
      const s = Math.sqrt(1 + r(1, 1) - r(0, 0) - r(2, 2)) * 2;
      qw = (r(0, 2) - r(2, 0)) / s; qx = (r(0, 1) + r(1, 0)) / s; qy = s / 4; qz = (r(1, 2) + r(2, 1)) / s;
    } else {
      const s = Math.sqrt(1 + r(2, 2) - r(0, 0) - r(1, 1)) * 2;
      qw = (r(1, 0) - r(0, 1)) / s; qx = (r(0, 2) + r(2, 0)) / s; qy = (r(1, 2) + r(2, 1)) / s; qz = s / 4;
    }
    const round = (v) => Math.round(v * 1e9) / 1e9 + 0;  // no -0
    return [qx, qy, qz, qw, r(0, 3) / 1000, r(1, 3) / 1000, r(2, 3) / 1000].map(round);
  }

  return { PRESETS, paramsFor, guess, ousterExtrinsics };
})();

if (typeof module !== 'undefined') module.exports = SensorPresets;
