#!/usr/bin/env python3
"""Boreas (s3://boreas, CC BY 4.0, pyboreas DATA_LICENSE.md) sequence, streamed from S3 into RKO-LIO through the pip
package's driver (no bag on disk: one 23-minute sequence is ~70 GB of LiDAR), or into a ROS 2 bag (--bag, for the
equivalence check of the two paths on a slice).

usage: p11_boreas_stream.py SEQUENCE OUT_DIR [--params PARAMS.yaml] [--bag OUT_BAG] [--start N] [--max-lidar N]
                            [--rig-yaml OUT.yaml [--rig-only]] [--jobs 16]
       e.g. boreas-2021-01-26-11-22

Read (and nothing else; applanix/*_poses.csv and gps_post_process.csv are never fetched here):
  lidar/<us>.bin           Velodyne Alpha Prime, float32 [x, y, z, intensity, laser id, t]; t in seconds relative to
                           the file name's time (about -0.052 .. +0.052: the name is the middle of the revolution)
  applanix/imu_raw.csv     GPSTime [s, UTC], wz, wy, wx [rad/s], az, ay, ax [m/s^2], IMU body frame (x backwards,
                           y left, z down; DATA_REFERENCE.md)
  calib/T_applanix_lidar.txt
Messages, in stamp order (an IMU sample goes before a scan with the same or a later stamp):
  /points  PointCloud2, frame "lidar", stamp = file time + min(t) (rounded down to a microsecond), fields x, y, z,
           intensity float32, ring uint16, t float32 (seconds since the stamp, >= 0): every point kept
  /imu     Imu, frame "imu", the raw IMU as recorded (no orientation)
Rig (base_frame = the LiDAR, so the odometry is the LiDAR's pose, as applanix/lidar_poses.csv):
  T_applanix_imu: rotation x_app = -y_imu, y_app = -x_imu, z_app = -z_imu (fitted on boreas-2021-01-26-11-22 from
  imu_raw.csv against the post-processed imu.csv: angular-velocity residual 7e-5 rad/s), no lever arm (none is
  documented). extrinsic_imu2base = T_lidar_applanix * T_applanix_imu, extrinsic_lidar2base = identity.
--imu dmu (Boreas-RT): imu/dmu_imu.csv instead (Silicon Sensing DMU41 as recorded, 200 Hz, time in ns, wx, wy, wz
  [rad/s], ax, ay, az [m/s^2] in the DMU frame), extrinsic from calib/T_applanix_dmu.txt (rotation and lever arm).
  Boreas-RT's applanix/imu.csv feeds its reference and is not used (DATA_RT_REFERENCE.md).
--drop dark | dark_isolated (snow filter, phase D of bench_report/data/boreas_2026-11-29/plan.txt): returns taken for
  falling snow are left out of each scan before the odometry sees it. dark: zero intensity, more than 0.4 m above the
  road (sensor z > -1.8) and within 30 m. dark_isolated: those, and the returns at 2.5..15 m alone or with one other
  point in their 0.5 m voxel within the scan (p11_boreas_snow_map.py's rules, per scan).
Also writes OUT_DIR/frame_stats.csv: per scan, its stamp (us), point count and median range (an enclosure measure:
  p12_tunnel_score.py finds the tunnel by it, without the reference).
Writes OUT_DIR/odometry_tum.txt and odometry.csv (as python -m lidarslam odometry), summary.json.
"""
import argparse
import concurrent.futures as cf
import csv
import hashlib
import io
import json
import re
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

BUCKET = 'https://boreas.s3.us-west-2.amazonaws.com'
LIDAR, IMU = '/points', '/imu'
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('t', '<f4')])
R_APP_IMU = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def get(key, tries=6):
    for k in range(tries):
        try:
            with urllib.request.urlopen(f'{BUCKET}/{key}', timeout=120) as r:
                return r.read()
        except Exception:  # noqa: BLE001 - network: retry with backoff, then fail loudly
            if k == tries - 1:
                raise
            time.sleep(2 ** k)


def list_keys(prefix):
    keys, token = [], None
    while True:
        q = f'?list-type=2&prefix={prefix}' + (f'&continuation-token={urllib.parse.quote(token)}' if token else '')
        x = get(q).decode()
        keys += re.findall(r'<Key>([^<]+)</Key>', x)
        m = re.search(r'<NextContinuationToken>([^<]+)</NextContinuationToken>', x)
        if not m:
            return keys
        token = m.group(1)


def R_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([x, y, z, w])


def flat_params(path):
    import yaml
    d = yaml.safe_load(open(path))
    if isinstance(d, dict) and len(d) == 1 and isinstance(next(iter(d.values())), dict) \
            and 'ros__parameters' in next(iter(d.values())):
        d = next(iter(d.values()))['ros__parameters']
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sequence')
    ap.add_argument('out')
    ap.add_argument('--params', help='merged parameter file (G + rig keys); required unless --bag')
    ap.add_argument('--bag', help='write a ROS 2 bag here instead of running the odometry')
    ap.add_argument('--start', type=int, default=0, help='first LiDAR file (index in time order)')
    ap.add_argument('--max-lidar', type=int)
    ap.add_argument('--rig-yaml')
    ap.add_argument('--rig-only', action='store_true', help='write --rig-yaml and stop')
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--drop', choices=('none', 'dark', 'dark_isolated'), default='none')
    ap.add_argument('--blank', nargs=2, type=float, metavar=('START_S', 'DUR_S'),
                    help='an artificial LiDAR-blind stretch: scans from START_S s after the first for DUR_S s are\n                    sent without points (bench_report/data/pohang_2026-12-02/plan.txt, land check)')
    ap.add_argument('--imu', choices=('applanix_raw', 'dmu'), default='applanix_raw')
    a = ap.parse_args()
    seq = a.sequence.strip('/')
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    T_app_lidar = np.loadtxt(io.BytesIO(get(f'{seq}/calib/T_applanix_lidar.txt')))
    if a.imu == 'dmu':
        T_app_imu = np.loadtxt(io.BytesIO(get(f'{seq}/calib/T_applanix_dmu.txt')))
    else:
        T_app_imu = np.eye(4)
        T_app_imu[:3, :3] = R_APP_IMU
    T_lidar_imu = np.linalg.inv(T_app_lidar) @ T_app_imu
    rig = {'imu': [*R_to_quat(T_lidar_imu[:3, :3]).tolist(), *T_lidar_imu[:3, 3].tolist()],
           'lidar': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]}
    if a.rig_yaml:
        with open(a.rig_yaml, 'w') as f:
            f.write(f'# Boreas rig keys (p11_boreas_stream.py --imu {a.imu}, {seq}/calib; base = the LiDAR)\n')
            f.write('/**:\n  ros__parameters:\n    base_frame: lidar\n    imu_acceleration_unit: mps2\n')
            for name in ('imu', 'lidar'):
                f.write(f'    extrinsic_{name}2base_quat_xyzw_xyz: [{", ".join(repr(float(v)) for v in rig[name])}]\n')
    if a.rig_only:
        return

    if a.imu == 'dmu':
        imu_raw = get(f'{seq}/imu/dmu_imu.csv')
        d = np.loadtxt(io.BytesIO(imu_raw), delimiter=',', skiprows=1, dtype=np.float64, ndmin=2)
        ns = np.loadtxt(io.BytesIO(imu_raw), delimiter=',', skiprows=1, usecols=0, dtype=np.int64, ndmin=1)
        imu_us = ns // 1000
        imu = np.empty_like(d)  # the applanix_raw column layout: t, wz, wy, wx, az, ay, ax
        imu[:, 0] = imu_us * 1e-6
        imu[:, 1:4] = d[:, 3:0:-1]
        imu[:, 4:7] = d[:, 6:3:-1]
    else:
        imu_raw = get(f'{seq}/applanix/imu_raw.csv')
        imu = np.loadtxt(io.BytesIO(imu_raw), delimiter=',', skiprows=1, dtype=np.float64, ndmin=2)
        imu_us = np.round(imu[:, 0] * 1e6).astype(np.int64)
    order = np.argsort(imu_us, kind='stable')
    imu_us, imu = imu_us[order], imu[order]

    keys = sorted((k for k in list_keys(f'{seq}/lidar/') if re.search(r'/\d+\.bin$', k)),
                  key=lambda k: int(k.rsplit('/', 1)[1][:-4]))
    n_all = len(keys)
    keys = keys[a.start:]
    if a.max_lidar:
        keys = keys[:a.max_lidar]

    store = get_typestore(Stores.ROS2_JAZZY)
    T = store.types
    fields = [T['sensor_msgs/msg/PointField'](name=n, offset=POINT.fields[n][1], datatype=d, count=1)
              for n, d in (('x', 7), ('y', 7), ('z', 7), ('intensity', 7), ('ring', 4), ('t', 7))]
    v3, cov = T['geometry_msgs/msg/Vector3'], np.zeros(9)

    def header(us, frame):
        return T['std_msgs/msg/Header'](stamp=T['builtin_interfaces/msg/Time'](sec=int(us // 10**6),
                                                                              nanosec=int(us % 10**6) * 1000),
                                        frame_id=frame)

    if a.bag:
        from rosbags.rosbag2 import StoragePlugin, Writer
        writer = Writer(a.bag, version=9, storage_plugin=StoragePlugin.MCAP)
        writer.open()
        conn = {LIDAR: writer.add_connection(LIDAR, 'sensor_msgs/msg/PointCloud2', typestore=store),
                IMU: writer.add_connection(IMU, 'sensor_msgs/msg/Imu', typestore=store)}

        def emit(topic, us, msg, name):
            writer.write(conn[topic], int(us) * 1000, store.serialize_cdr(msg, name))
    else:
        from lidarslam import io as lio
        from lidarslam.odometry import make_driver
        params = flat_params(a.params)
        params['lidar_topic'], params['imu_topic'] = LIDAR, IMU
        driver = make_driver(params)
        rows = []

        def emit(topic, us, msg, name):
            if topic == IMU:
                driver.add_imu(lio.to_imu_sample(msg))
            else:
                driver.add_lidar(lio.to_packed_cloud(msg))
            for o in driver.take_outputs():
                rows.append([o['time_ns'], *o['pose']])

    stats = {'lidar': 0, 'points': 0, 'imu': 0, 'min_t_s': 0.0, 'max_t_s': 0.0, 'bad_size': 0}
    sha = hashlib.sha256()
    first_us = int(keys[0].rsplit('/', 1)[1][:-4]) - 200000 if keys else 0
    imu_i = int(np.searchsorted(imu_us, first_us))  # a slice starts with the IMU of the 0.2 s before it

    def flush_imu(until_us):
        nonlocal imu_i
        while imu_i < len(imu_us) and imu_us[imu_i] <= until_us:
            r = imu[imu_i]
            emit(IMU, imu_us[imu_i], T['sensor_msgs/msg/Imu'](
                header=header(imu_us[imu_i], 'imu'),
                orientation=T['geometry_msgs/msg/Quaternion'](x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov,
                angular_velocity=v3(x=r[3], y=r[2], z=r[1]), angular_velocity_covariance=cov,
                linear_acceleration=v3(x=r[6], y=r[5], z=r[4]), linear_acceleration_covariance=cov),
                'sensor_msgs/msg/Imu')
            stats['imu'] += 1
            imu_i += 1

    fstats = open(out / 'frame_stats.csv', 'w')
    fstats.write('stamp_us,points,median_range_m\n')
    t0 = time.time()
    with cf.ThreadPoolExecutor(a.jobs) as pool:
        window = a.jobs * 4
        futs = [pool.submit(get, k) for k in keys[:window]]
        for n, key in enumerate(keys):
            data = futs[n].result()
            futs[n] = None
            if n + window < len(keys):
                futs.append(pool.submit(get, keys[n + window]))
            sha.update(data)
            if len(data) % 24:
                stats['bad_size'] += 1
                data = data[:len(data) - len(data) % 24]
            p = np.frombuffer(data, np.float32).reshape(-1, 6)
            if a.blank and len(p):
                t_rel = (int(key.rsplit('/', 1)[1][:-4]) - int(keys[0].rsplit('/', 1)[1][:-4])) * 1e-6
                if a.blank[0] <= t_rel < a.blank[0] + a.blank[1]:
                    stats['blanked'] = stats.get('blanked', 0) + 1
                    p = p[:0]
            if a.drop != 'none' and len(p):
                xyz = p[:, :3].astype(np.float64)
                r = np.linalg.norm(xyz, axis=1)
                snow = (p[:, 3] == 0) & (p[:, 2] > -1.8) & (r < 30.0)
                if a.drop == 'dark_isolated':
                    band = (r >= 2.5) & (r < 15.0)
                    vox = np.floor(xyz[band] / 0.5).astype(np.int64)
                    _, inv, cnt = np.unique(vox, axis=0, return_inverse=True, return_counts=True)
                    snow[np.flatnonzero(band)] |= cnt[inv.ravel()] <= 2
                stats['dropped'] = stats.get('dropped', 0) + int(snow.sum())
                p = p[~snow]
            name_us = int(key.rsplit('/', 1)[1][:-4])
            shift_us = int(np.floor(float(p[:, 5].min()) * 1e6)) if len(p) else 0
            us = name_us + shift_us
            o = np.empty(len(p), POINT)
            o['x'], o['y'], o['z'], o['intensity'] = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
            o['ring'] = p[:, 4].astype(np.uint16)
            o['t'] = (p[:, 5].astype(np.float64) - shift_us * 1e-6).astype(np.float32)
            if len(p):
                stats['min_t_s'] = min(stats['min_t_s'], float(p[:, 5].min()))
                stats['max_t_s'] = max(stats['max_t_s'], float(p[:, 5].max()))
            fstats.write(f'{us},{len(p)},{float(np.median(np.linalg.norm(p[:, :3], axis=1))) if len(p) else 0:.3f}\n')
            flush_imu(us)
            emit(LIDAR, us, T['sensor_msgs/msg/PointCloud2'](
                header=header(us, 'lidar'), height=1, width=len(o), fields=fields, is_bigendian=False,
                point_step=POINT.itemsize, row_step=POINT.itemsize * len(o), data=o.view(np.uint8).ravel(),
                is_dense=True), 'sensor_msgs/msg/PointCloud2')
            stats['lidar'] += 1
            stats['points'] += len(o)
            if n % 500 == 0:
                print(f'{n}/{len(keys)} {time.time() - t0:.0f} s', file=sys.stderr, flush=True)
    fstats.close()
    flush_imu(int(keys[-1].rsplit('/', 1)[1][:-4]) + 10**6 if keys else 0)
    if a.bag:
        writer.close()
    else:
        for o in driver.take_outputs():
            rows.append([o['time_ns'], *o['pose']])
        driver.write_tum(str(out / 'odometry_tum.txt'))
        with (out / 'odometry.csv').open('w', newline='') as h:
            w = csv.writer(h)
            w.writerow(['time_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
            for r in rows:
                w.writerow([r[0], *(repr(float(v)) for v in r[1:])])
        stats['poses'] = len(rows)
        stats['dropped_trailing_frames'] = driver.pending_lidar_frames
    summary = {'sequence': seq, 'lidar_files_total': n_all, 'start': a.start, 'lidar_files': len(keys),
               'lidar_sha256_concat': sha.hexdigest(), 'imu_raw_sha256': hashlib.sha256(imu_raw).hexdigest(),
               'rig': rig, 'written': stats, 'wall_s': time.time() - t0}
    text = json.dumps(summary, indent=1)
    print(text)
    (out / 'summary.json').write_text(text + '\n')


if __name__ == '__main__':
    main()
