#!/usr/bin/env python3
"""SubSurfaceGeoRobo (Freiberg silver mine "Reiche Zeche", PANGAEA 10.1594/PANGAEA.975532, CC BY 4.0) ROS 1 bag into
RKO-LIO through the pip package's driver (bench_report/data/mine_2026-12-02/plan.txt).

usage: p13_mine_stream.py BAG OUT_DIR --params PARAMS.yaml
       p13_mine_stream.py BAG OUT_DIR --rig-yaml OUT.yaml --rig-only

Read (and nothing else; /robot/robotnik_base_control/odom and /tf are never used):
  /robot/front_laser/points  RoboSense RS-LiDAR-16, organised 16 x ~1800, fields x, y, z (float32, NaN where no return),
                             intensity; no per-point time and no ring
  /robot/imu/data            LITEF IMU, 200 Hz, frame robot_imu_link
  /tf_static                 robot_base_link -> robot_front_laser_base_link and -> robot_imu_link (the extrinsic)
Point time (scan_points()): the columns are in firing order (azimuth falls with the column index), so a point in column
  c of W gets t = c / W * 0.1 s (10 Hz). The header stamp is taken as the scan's END (rslidar_sdk's default,
  ts_first_point false), so the cloud is stamped header - 0.1 s and t counts from there (>= 0). Ring = row.
Rig (base_frame = the LiDAR, as p11): extrinsic_imu2base = T_lidar_imu from /tf_static; extrinsic_lidar2base = identity.
Writes OUT_DIR/odometry_tum.txt, odometry.csv, frame_stats.csv (stamp_us, points, median_range_m), summary.json.
"""
import argparse
import csv
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

LIDAR, IMU = '/robot/front_laser/points', '/robot/imu/data'
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('t', '<f4')])
SCAN_S = 0.1


def R_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([x, y, z, w])


def quat_to_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def ros1_store(reader):
    st = get_typestore(Stores.ROS1_NOETIC)
    for c in reader.connections:
        if c.msgtype not in st.fielddefs:
            st.register(get_types_from_msg(c.msgdef.data, c.msgtype))
    return st


def rig_from_tf(reader, st):
    tf = {}
    for c, _, raw in reader.messages(connections=[c for c in reader.connections if c.topic == '/tf_static']):
        for tr in st.deserialize_ros1(raw, c.msgtype).transforms:
            q, p = tr.transform.rotation, tr.transform.translation
            T = np.eye(4)
            T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
            T[:3, 3] = [p.x, p.y, p.z]
            tf[(tr.header.frame_id, tr.child_frame_id)] = T
    T_b_l = tf[('robot_base_link', 'robot_front_laser_base_link')] @ tf[('robot_front_laser_base_link',
                                                                          'robot_front_laser_link')]
    T_b_i = tf[('robot_base_link', 'robot_imu_link')]
    return np.linalg.inv(T_b_l) @ T_b_i, T_b_l


def scan_points(msg, stamp='end'):
    """(stamp_us of the scan start, POINT array of the finite returns) of one organised RS-16 cloud; stamp: what the
    header stamp marks ('end' as rslidar_sdk's default, 'start' for the development check of plan.txt)."""
    H, W, step = int(msg.height), int(msg.width), int(msg.point_step)
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(H * W, step)
    off = {f.name: f.offset for f in msg.fields}
    f32 = lambda name: raw[:, off[name]:off[name] + 4].copy().view(np.float32).ravel()  # noqa: E731
    x, y, z, i = f32('x'), f32('y'), f32('z'), f32('intensity')
    row, col = np.divmod(np.arange(H * W), W)
    ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    o = np.empty(int(ok.sum()), POINT)
    o['x'], o['y'], o['z'], o['intensity'] = x[ok], y[ok], z[ok], i[ok]
    o['ring'] = row[ok].astype(np.uint16)
    o['t'] = (col[ok] / W * SCAN_S).astype(np.float32)
    end_us = int(msg.header.stamp.sec) * 10**6 + int(msg.header.stamp.nanosec) // 1000
    return end_us - (int(SCAN_S * 1e6) if stamp == 'end' else 0), o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--params')
    ap.add_argument('--rig-yaml')
    ap.add_argument('--rig-only', action='store_true')
    ap.add_argument('--stamp', choices=('end', 'start'), default='end')
    ap.add_argument('--bag-out', help='write the converted /points and /imu as a ROS 2 bag (MCAP) instead of running')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    reader = Reader(a.bag)
    reader.open()
    st1 = ros1_store(reader)
    T_l_i, _ = rig_from_tf(reader, st1)
    rig = {'imu': [*R_to_quat(T_l_i[:3, :3]).tolist(), *T_l_i[:3, 3].tolist()], 'lidar': [0.0, 0.0, 0.0, 1.0, 0, 0, 0]}
    if a.rig_yaml:
        with open(a.rig_yaml, 'w') as f:
            f.write(f'# SubSurfaceGeoRobo rig keys (p13_mine_stream.py, /tf_static of {Path(a.bag).name}; base = the LiDAR)\n')
            f.write('/**:\n  ros__parameters:\n    base_frame: lidar\n    imu_acceleration_unit: mps2\n')
            for name in ('imu', 'lidar'):
                f.write(f'    extrinsic_{name}2base_quat_xyzw_xyz: [{", ".join(repr(float(v)) for v in rig[name])}]\n')
    if a.rig_only:
        return

    st = get_typestore(Stores.ROS2_JAZZY)
    if a.bag_out:
        from rosbags.rosbag2 import StoragePlugin, Writer
        writer = Writer(a.bag_out, version=9, storage_plugin=StoragePlugin.MCAP)
        writer.open()
        wconn = {'/points': writer.add_connection('/points', 'sensor_msgs/msg/PointCloud2', typestore=st),
                 '/imu': writer.add_connection('/imu', 'sensor_msgs/msg/Imu', typestore=st)}

        class _Bag:  # the driver's interface, writing instead (stamps in us; scan_points' rules unchanged)
            pending_lidar_frames = 0

            def add_imu(self, msg):
                writer.write(wconn['/imu'], _ns(msg.header), st.serialize_cdr(msg, 'sensor_msgs/msg/Imu'))

            def add_lidar(self, msg):
                writer.write(wconn['/points'], _ns(msg.header), st.serialize_cdr(msg, 'sensor_msgs/msg/PointCloud2'))

            def take_outputs(self):
                return []

        def _ns(h):
            return int(h.stamp.sec) * 10**9 + int(h.stamp.nanosec)
        driver = _Bag()
        lio = type('L', (), {'to_imu_sample': staticmethod(lambda m: m), 'to_packed_cloud': staticmethod(lambda m: m)})
    else:
        import yaml
        from lidarslam import io as lio
        from lidarslam.odometry import make_driver
        d = yaml.safe_load(open(a.params))
        params = next(iter(d.values()))['ros__parameters'] if len(d) == 1 else d
        params['lidar_topic'], params['imu_topic'] = LIDAR, IMU
        driver = make_driver(params)
    T = st.types
    fields = [T['sensor_msgs/msg/PointField'](name=n, offset=POINT.fields[n][1], datatype=dt, count=1)
              for n, dt in (('x', 7), ('y', 7), ('z', 7), ('intensity', 7), ('ring', 4), ('t', 7))]
    v3, cov = T['geometry_msgs/msg/Vector3'], np.zeros(9)

    def header(us, frame):
        return T['std_msgs/msg/Header'](stamp=T['builtin_interfaces/msg/Time'](sec=int(us // 10**6),
                                                                              nanosec=int(us % 10**6) * 1000),
                                        frame_id=frame)

    rows, stats = [], {'lidar': 0, 'points': 0, 'imu': 0, 'imu_out_of_order': 0}
    sha = hashlib.sha256()
    fstats = open(out / 'frame_stats.csv', 'w')
    fstats.write('stamp_us,points,median_range_m\n')
    conns = [c for c in reader.connections if c.topic in (LIDAR, IMU)]
    # Messages in bag order; a scan is held until the IMU has passed its end (the driver wants the IMU first).
    pending, last_imu_us, t0 = [], -1, time.time()

    def push_scan(us, o):
        driver.add_lidar(lio.to_packed_cloud(T['sensor_msgs/msg/PointCloud2'](
            header=header(us, 'lidar'), height=1, width=len(o), fields=fields, is_bigendian=False,
            point_step=POINT.itemsize, row_step=POINT.itemsize * len(o), data=o.view(np.uint8).ravel(),
            is_dense=True)))

    for c, _, raw in reader.messages(connections=conns):
        m = st1.deserialize_ros1(raw, c.msgtype)
        if c.topic == IMU:
            us = int(m.header.stamp.sec) * 10**6 + int(m.header.stamp.nanosec) // 1000
            if us <= last_imu_us:
                stats['imu_out_of_order'] += 1
                continue
            while pending and pending[0][0] + int(SCAN_S * 1e6) <= us:
                push_scan(*pending.pop(0))
            last_imu_us = us
            w_, a_ = m.angular_velocity, m.linear_acceleration
            driver.add_imu(lio.to_imu_sample(T['sensor_msgs/msg/Imu'](
                header=header(us, 'imu'), orientation=T['geometry_msgs/msg/Quaternion'](x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=cov, angular_velocity=v3(x=w_.x, y=w_.y, z=w_.z), angular_velocity_covariance=cov,
                linear_acceleration=v3(x=a_.x, y=a_.y, z=a_.z), linear_acceleration_covariance=cov)))
            stats['imu'] += 1
        else:
            us, o = scan_points(m, a.stamp)
            sha.update(bytes(m.data))
            r = np.sqrt(o['x'].astype(np.float64) ** 2 + o['y'] ** 2 + o['z'] ** 2)
            fstats.write(f'{us},{len(o)},{float(np.median(r)) if len(o) else 0:.3f}\n')
            pending.append((us, o))
            stats['lidar'] += 1
            stats['points'] += len(o)
        for out_ in driver.take_outputs():
            rows.append([out_['time_ns'], *out_['pose']])
        if stats['lidar'] % 500 == 1 and c.topic == LIDAR:
            print(f"{stats['lidar']} scans {time.time() - t0:.0f} s", file=sys.stderr, flush=True)
    for p in pending:
        push_scan(*p)
    fstats.close()
    for out_ in driver.take_outputs():
        rows.append([out_['time_ns'], *out_['pose']])
    if a.bag_out:
        writer.close()
        print(json.dumps(stats))
        return
    driver.write_tum(str(out / 'odometry_tum.txt'))
    with (out / 'odometry.csv').open('w', newline='') as h:
        w = csv.writer(h)
        w.writerow(['time_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
        for r in rows:
            w.writerow([r[0], *(repr(float(v)) for v in r[1:])])
    stats['poses'] = len(rows)
    stats['dropped_trailing_frames'] = driver.pending_lidar_frames
    summary = {'bag': Path(a.bag).name, 'lidar_sha256_concat': sha.hexdigest(), 'rig': rig, 'written': stats,
               'wall_s': time.time() - t0}
    text = json.dumps(summary, indent=1)
    print(text)
    (out / 'summary.json').write_text(text + '\n')


if __name__ == '__main__':
    main()
