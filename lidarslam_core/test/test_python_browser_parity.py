"""The browser app's helpers in the pip package: run report, Ouster metadata, Livox CustomMsg.

* ``lidarslam.run_report`` follows the rules of ``docs/demo/run_diagnostics.js``: a healthy straight
  path reports nothing; a stretch where the speed estimate says the sensor moves but the position
  stays is ``weak_geometry``; a pause in the data is a ``gap``; a leap is a ``jump``.
* ``lidarslam.ouster`` turns ouster-ros metadata into RKO-LIO extrinsics as
  ``docs/demo/sensor_presets.js`` ``ousterExtrinsics`` does, and ``odometry.run`` fills them in from
  a log's ``/ouster/metadata`` when the parameters give none (explicit ones win).
* ``lidarslam.io`` reads ``livox_ros_driver2/msg/CustomMsg`` as a PointCloud2 with ``offset_time``.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

lidarslam = pytest.importorskip('lidarslam')
import numpy as np  # noqa: E402

from lidarslam import ouster, run_report  # noqa: E402

LIDAR_TO_SENSOR = [-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 36.18, 0, 0, 0, 1]
IMU_TO_SENSOR = [1, 0, 0, 6.253, 0, 1, 0, -11.775, 0, 0, 1, 7.645, 0, 0, 0, 1]


# ------------------------------------------------------------------------------- run report ---
def _straight(n: int = 100, speed: float = 2.0):
    times = [k * 0.1 for k in range(n)]
    positions = [[speed * t, 0.0, 0.0] for t in times]
    quats = [[0.0, 0.0, 0.0, 1.0]] * n
    return times, positions, quats, [speed] * n


def test_run_report_healthy_path_is_clean() -> None:
    assert run_report.analyze(*_straight()) == []


def test_run_report_finds_the_three_problems() -> None:
    times, positions, quats, speeds = _straight()
    for k in range(20, 40):  # 2 s where the position stalls while the speed estimate says 2 m/s
        positions[k] = list(positions[20])
    for k in range(40, 100):
        positions[k] = [positions[20][0] + 2.0 * (k - 40) * 0.1, 0.0, 0.0]
    positions[70] = [positions[70][0], 5.0, 0.0]  # a 5 m leap sideways, and back
    times = times[:80] + [t + 1.2 for t in times[80:]]  # 1.2 s of missing data after 7.9 s
    kinds = [i['kind'] for i in run_report.analyze(times, positions, quats, speeds)]
    assert 'weak_geometry' in kinds and 'gap' in kinds and 'jump' in kinds
    weak = next(i for i in run_report.analyze(times, positions, quats, speeds) if i['kind'] == 'weak_geometry')
    assert 1.5 <= weak['start'] <= 2.1 and 3.5 <= weak['end'] <= 4.2
    line = run_report.describe(weak, times[0])
    assert 'could not tell how far' in line


# --------------------------------------------------------------------------- Ouster metadata ---
def test_ouster_extrinsics_from_both_metadata_layouts() -> None:
    nested = json.dumps({'lidar_intrinsics': {'lidar_to_sensor_transform': LIDAR_TO_SENSOR},
                         'imu_intrinsics': {'imu_to_sensor_transform': IMU_TO_SENSOR}})
    flat = json.dumps({'lidar_to_sensor_transform': LIDAR_TO_SENSOR, 'imu_to_sensor_transform': IMU_TO_SENSOR})
    got = ouster.extrinsics_from_metadata(nested, 'os_lidar', 'os_imu')
    assert got == {'lidar': [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.03618],
                   'imu': [0.0, 0.0, 0.0, 1.0, 0.006253, -0.011775, 0.007645], 'base': 'os_sensor'}
    assert ouster.extrinsics_from_metadata(flat, 'os_sensor', 'os_imu')['lidar'] == [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    assert ouster.extrinsics_from_metadata(flat, 'velodyne', 'imu') is None
    assert ouster.extrinsics_from_metadata('{}', 'os_lidar', 'os_imu') is None


# ----------------------------------------------------------------------- logs and odometry ---
def _room(rng, n: int = 6000):
    half = np.array([4.0, 3.0, 1.5])
    pts = rng.uniform(-half, half, size=(n, 3))
    axis = rng.integers(0, 3, size=n)
    pts[np.arange(n), axis] = rng.choice([-1.0, 1.0], size=n) * half[axis]
    boxes = rng.uniform([-3, -2, -1.5], [3, 2, 0.0], size=(800, 3))
    boxes[:, 0] = np.round(boxes[:, 0])
    return np.vstack([pts, boxes])


def _write_log(path: Path, kind: str) -> None:
    """A static sensor in a box room: 3 s of IMU (gravity only) and 10 Hz scans. ``kind``:
    'ouster' (cloud in os_lidar turned 180 deg, IMU in os_imu, /ouster/metadata) or 'livox'
    (livox_ros_driver2/msg/CustomMsg)."""
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    ts = get_typestore(Stores.ROS2_JAZZY)
    ts.register({
        **get_types_from_msg('uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\n'
                             'uint8 tag\nuint8 line\n', 'livox_ros_driver2/msg/CustomPoint'),
        **get_types_from_msg('std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\n'
                             'uint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n',
                             'livox_ros_driver2/msg/CustomMsg'),
    })
    m = ts.types
    rng = np.random.default_rng(7)
    room = _room(rng)
    rot = np.array(LIDAR_TO_SENSOR, float).reshape(4, 4)
    start = 1_700_000_000 * 10**9
    lidar_type = 'livox_ros_driver2/msg/CustomMsg' if kind == 'livox' else 'sensor_msgs/msg/PointCloud2'
    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP) as writer:
        lidar = writer.add_connection('/points', lidar_type, typestore=ts)
        imu = writer.add_connection('/imu', 'sensor_msgs/msg/Imu', typestore=ts)
        if kind == 'ouster':
            meta = writer.add_connection('/ouster/metadata', 'std_msgs/msg/String', typestore=ts)
            text = json.dumps({'lidar_intrinsics': {'lidar_to_sensor_transform': LIDAR_TO_SENSOR},
                               'imu_intrinsics': {'imu_to_sensor_transform': IMU_TO_SENSOR}})
            writer.write(meta, start - 1, ts.serialize_cdr(m['std_msgs/msg/String'](data=text), 'std_msgs/msg/String'))
        events = [(start + k * 5_000_000, 'imu') for k in range(600)]
        events += [(start + 100_000_000 + k * 100_000_000, 'lidar') for k in range(28)]
        for stamp, which in sorted(events):
            sec, nsec = divmod(stamp, 10**9)
            frame = ('os_imu' if which == 'imu' else 'os_lidar') if kind == 'ouster' else which
            hdr = m['std_msgs/msg/Header'](stamp=m['builtin_interfaces/msg/Time'](sec=sec, nanosec=nsec), frame_id=frame)
            if which == 'imu':
                v3, q = m['geometry_msgs/msg/Vector3'], m['geometry_msgs/msg/Quaternion']
                msg = m['sensor_msgs/msg/Imu'](
                    header=hdr, orientation=q(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=np.zeros(9),
                    angular_velocity=v3(x=0.0, y=0.0, z=0.0), angular_velocity_covariance=np.zeros(9),
                    linear_acceleration=v3(x=0.0, y=0.0, z=9.81), linear_acceleration_covariance=np.zeros(9))
                writer.write(imu, stamp, ts.serialize_cdr(msg, 'sensor_msgs/msg/Imu'))
                continue
            pts = room + rng.normal(0.0, 0.005, size=room.shape)
            offsets = np.linspace(0, 99_000_000, len(pts)).astype(np.uint32)  # ns after the stamp
            if kind == 'livox':
                cp = m['livox_ros_driver2/msg/CustomPoint']
                points = [cp(offset_time=int(o), x=float(p[0]), y=float(p[1]), z=float(p[2]), reflectivity=10, tag=0, line=0)
                          for o, p in zip(offsets, pts)]
                msg = m['livox_ros_driver2/msg/CustomMsg'](header=hdr, timebase=stamp, point_num=len(points), lidar_id=0,
                                                           rsvd=np.zeros(3, np.uint8), points=points)
                writer.write(lidar, stamp, ts.serialize_cdr(msg, lidar_type))
                continue
            in_lidar = (pts + np.array(IMU_TO_SENSOR[3::4][:3]) / 1000 - rot[:3, 3] / 1000) @ rot[:3, :3]
            rec = np.zeros(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('t', '<u4')])
            rec['x'], rec['y'], rec['z'], rec['t'] = in_lidar[:, 0], in_lidar[:, 1], in_lidar[:, 2], offsets
            pf = m['sensor_msgs/msg/PointField']
            fields = [pf(name=n, offset=4 * k, datatype=6 if n == 't' else 7, count=1) for k, n in enumerate('xyzt')]
            msg = m['sensor_msgs/msg/PointCloud2'](header=hdr, height=1, width=len(pts), fields=fields, is_bigendian=False,
                                                   point_step=16, row_step=16 * len(pts), data=rec.view(np.uint8).copy(),
                                                   is_dense=True)
            writer.write(lidar, stamp, ts.serialize_cdr(msg, lidar_type))


def _core_or_skip():
    core = pytest.importorskip('lidarslam._core')
    if not hasattr(core, 'OdometryDriver'):
        pytest.skip('lidarslam built without the frontend')
    return core


BASE_PARAMS = {'imu_topic': '/imu', 'lidar_topic': '/points', 'voxel_size': 0.25}


def test_ouster_metadata_fills_the_extrinsics(tmp_path: Path) -> None:
    _core_or_skip()
    from lidarslam.odometry import run
    log = tmp_path / 'log'
    _write_log(log, 'ouster')
    params = dict(BASE_PARAMS)
    filled = ouster.fill_parameters(dict(params), log)
    assert filled is not None and filled['lidar'] == [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.03618]
    summary = run(log, params, tmp_path / 'out')  # no extrinsics given: from the metadata
    poses = np.loadtxt(summary['tum'])
    assert len(poses) >= 20 and np.abs(poses[:, 1:4]).max() < 0.05
    report = json.loads(Path(summary['run_report']).read_text())
    assert summary['issues'] == 0 and report['issues'] == []
    # Extrinsics the parameters give win over the metadata.
    explicit = dict(BASE_PARAMS, extrinsic_lidar2base_quat_xyzw_xyz=[0, 0, 0, 1, 0, 0, 0],
                    extrinsic_imu2base_quat_xyzw_xyz=[0, 0, 0, 1, 0, 0, 0])
    assert ouster.fill_parameters(explicit, log) is None
    assert explicit['extrinsic_lidar2base_quat_xyzw_xyz'] == [0, 0, 0, 1, 0, 0, 0]


def test_livox_custom_msg_reads_and_maps(tmp_path: Path) -> None:
    _core_or_skip()
    from lidarslam.io import SensorLog
    from lidarslam.odometry import run
    log = tmp_path / 'log'
    _write_log(log, 'livox')
    with SensorLog(log) as reader:
        cloud = next(r.message for r in reader.records(['/points']))
    assert [f.name for f in cloud.fields] == ['offset_time', 'x', 'y', 'z', 'intensity', 'tag', 'line']
    assert cloud.point_step == 20 and cloud.width == 6800
    data = np.frombuffer(bytes(cloud.data), dtype=np.uint8).reshape(-1, 20)
    assert np.frombuffer(data[:, 0:4].tobytes(), '<u4')[-1] == 99_000_000
    params = dict(BASE_PARAMS, base_frame='lidar', extrinsic_lidar2base_quat_xyzw_xyz=[0, 0, 0, 1, 0, 0, 0],
                  extrinsic_imu2base_quat_xyzw_xyz=[0, 0, 0, 1, 0, 0, 0])
    summary = run(log, params, tmp_path / 'out')
    poses = np.loadtxt(summary['tum'])
    assert len(poses) >= 20 and np.abs(poses[:, 1:4]).max() < 0.05
    assert math.isclose(summary['issues'], 0)
