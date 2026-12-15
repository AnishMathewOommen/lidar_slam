#!/usr/bin/env python3
"""Pohang Canal Dataset (KAIST; registry.opendata.aws/pohang-canal-dataset, CC BY-NC 4.0: evaluation only, nothing
redistributed) sequence, streamed from S3 into RKO-LIO through the pip package's driver; the front LiDAR's zip is read
by HTTP range requests, one scan at a time (bench_report/data/pohang_2026-12-02/plan.txt).

usage: p14_pohang_stream.py SEQ OUT_DIR --params PARAMS.yaml [--start-s S] [--max-s S] [--jobs 16]
       p14_pohang_stream.py SEQ OUT_DIR --rig-yaml OUT.yaml --rig-only            e.g. pohang03

Read (and nothing else; navigation/gps.txt and baseline.txt are never read here):
  SEQ/lidar/lidar_front.zip   Ouster 64 x 2048; lidar_front/points/<ns>.bin, 28 bytes per point: x, y, z, intensity
                              float32, t uint32 (ns from the file's stamp, 0..0.1 s), 12 more bytes not used; all-zero
                              points are no return. Ring = index // 2048.
  SEQ/navigation.zip          navigation/ahrs.txt: unix time, orientation quaternion (not used), angular rate (rad/s),
                              linear acceleration (m/s^2), ~300 Hz, AHRS frame (x forward, y right, z down)
  SEQ/calibration.zip         calibration/extrinsics.json: lidar_front relative to the AHRS, quaternion (x, y, z, w)
                              and translation (m): T_ahrs_lidar.
  The LiDAR's own IMU (lidar_front/imu.txt) is not used: its acceleration reads 11.5 m/s^2 at rest on average
  (scale ~1.17) and its gyro has a 0.02 rad/s offset on pohang03.
Self filter (--self-box, on by default): returns inside the box the boat's own structure occupies in the LiDAR frame
  are dropped before the odometry: x -3.6..0.4, y -4.0..4.4, z -0.6..1.4 m (the 160 voxels of 0.2 m occupied in >= 80 %
  of 50 scans both in the canal and at sea on pohang03, x -3.3..0.1, y -3.7..4.1, z -0.3..1.1, plus 0.3 m).
Rig: base_frame = the LiDAR; extrinsic_imu2base = inv(T_ahrs_lidar); extrinsic_lidar2base = identity.
Writes OUT_DIR/odometry_tum.txt, odometry.csv, frame_stats.csv (stamp_us, points, median_range_m), summary.json.
"""
import argparse
import concurrent.futures as cf
import csv
import io
import json
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

BUCKET = 'https://pohang-canal-dataset.s3.amazonaws.com'
LIDAR, IMU = '/points', '/imu'
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('t', '<f4')])
RAW = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('i', '<f4'), ('t', '<u4'), ('rest', 'V8')])


class HTTPRange(io.RawIOBase):
    """A seekable read-only file over HTTP range requests (for zipfile)."""

    def __init__(self, url):
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method='HEAD'), timeout=60) as r:
            self.size = int(r.headers['Content-Length'])

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, off, whence=0):
        self.pos = off if whence == 0 else (self.pos + off if whence == 1 else self.size + off)
        return self.pos

    def read(self, n=-1):
        if n is None or n < 0:
            n = self.size - self.pos
        if n == 0 or self.pos >= self.size:
            return b''
        data = get_range(self.url, self.pos, min(self.pos + n, self.size) - 1)
        self.pos += len(data)
        return data

    def readinto(self, b):
        d = self.read(len(b))
        b[:len(d)] = d
        return len(d)


def get_range(url, a, b, tries=6):
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers={'Range': f'bytes={a}-{b}'})
            with urllib.request.urlopen(req, timeout=120) as r:
                return r.read()
        except Exception:  # noqa: BLE001 - network: retry with backoff, then fail loudly
            if k == tries - 1:
                raise
            time.sleep(2 ** k)


def get(url, tries=6):
    for k in range(tries):
        try:
            with urllib.request.urlopen(url, timeout=300) as r:
                return r.read()
        except Exception:  # noqa: BLE001
            if k == tries - 1:
                raise
            time.sleep(2 ** k)


def member_bytes(url, info):
    """One stored or deflated zip member, read by its own range request (thread-safe)."""
    import zlib
    head = get_range(url, info.header_offset, info.header_offset + 29)
    n, m = int.from_bytes(head[26:28], 'little'), int.from_bytes(head[28:30], 'little')
    start = info.header_offset + 30 + n + m
    raw = get_range(url, start, start + info.compress_size - 1)
    if info.compress_type == zipfile.ZIP_STORED:
        return raw
    return zlib.decompress(raw, -15)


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


def calib(seq, name='lidar_front'):
    z = zipfile.ZipFile(io.BytesIO(get(f'{BUCKET}/{seq}/calibration.zip')))
    e = json.loads(z.read('calibration/extrinsics.json'))[name]
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*e['quaternion'])
    T[:3, 3] = e['translation']
    return T  # T_ahrs_<name>


SELF_BOX = (-3.6, 0.4, -4.0, 4.4, -0.6, 1.4)


def scan_points(data, box=None):
    """POINT array of the returns of one front-LiDAR .bin (box: drop the returns inside it)."""
    r = np.frombuffer(data, RAW)
    ring = (np.arange(len(r)) // 2048).astype(np.uint16)
    ok = (r['x'] != 0) | (r['y'] != 0) | (r['z'] != 0)
    if box is not None:
        x0, x1, y0, y1, z0, z1 = box
        ok &= ~((r['x'] > x0) & (r['x'] < x1) & (r['y'] > y0) & (r['y'] < y1) & (r['z'] > z0) & (r['z'] < z1))
    o = np.empty(int(ok.sum()), POINT)
    o['x'], o['y'], o['z'], o['intensity'] = r['x'][ok], r['y'][ok], r['z'][ok], r['i'][ok]
    o['ring'] = ring[ok]
    o['t'] = (r['t'][ok] * 1e-9).astype(np.float32)
    return o


def flat_params(path):
    import yaml
    d = yaml.safe_load(open(path))
    if isinstance(d, dict) and len(d) == 1 and 'ros__parameters' in next(iter(d.values())):
        d = next(iter(d.values()))['ros__parameters']
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seq')
    ap.add_argument('out')
    ap.add_argument('--params')
    ap.add_argument('--rig-yaml')
    ap.add_argument('--rig-only', action='store_true')
    ap.add_argument('--start-s', type=float, default=0.0, help='skip this many seconds of scans')
    ap.add_argument('--max-s', type=float, help='stop after this many seconds of scans')
    ap.add_argument('--jobs', type=int, default=16)
    ap.add_argument('--no-self-box', action='store_true', help='keep the returns from the boat itself')
    ap.add_argument('--imu-offset-s', type=float, default=0.0,
                    help='added to the AHRS stamps (the AHRS clock against the LiDAR clock; plan.txt: -0.065 on pohang03)')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    T_ahrs_lidar = calib(a.seq)
    T_lidar_imu = np.linalg.inv(T_ahrs_lidar)
    rig = {'imu': [*R_to_quat(T_lidar_imu[:3, :3]).tolist(), *T_lidar_imu[:3, 3].tolist()],
           'lidar': [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]}
    if a.rig_yaml:
        with open(a.rig_yaml, 'w') as f:
            f.write(f'# Pohang rig keys (p14_pohang_stream.py, {a.seq}/calibration extrinsics.json lidar_front; base = the LiDAR)\n')
            f.write('/**:\n  ros__parameters:\n    base_frame: lidar\n    imu_acceleration_unit: mps2\n')
            for name in ('imu', 'lidar'):
                f.write(f'    extrinsic_{name}2base_quat_xyzw_xyz: [{", ".join(repr(float(v)) for v in rig[name])}]\n')
    if a.rig_only:
        return

    nav = zipfile.ZipFile(io.BytesIO(get(f'{BUCKET}/{a.seq}/navigation.zip')))
    ahrs = np.loadtxt(io.BytesIO(nav.read('navigation/ahrs.txt')), ndmin=2)
    ahrs = ahrs[np.argsort(ahrs[:, 0], kind='stable')]
    imu_us = np.round((ahrs[:, 0] + a.imu_offset_s) * 1e6).astype(np.int64)
    url = f'{BUCKET}/{a.seq}/lidar/lidar_front.zip'
    z = zipfile.ZipFile(HTTPRange(url))
    infos = sorted((i for i in z.infolist() if i.filename.endswith('.bin')),
                   key=lambda i: int(Path(i.filename).stem))
    ns = np.array([int(Path(i.filename).stem) for i in infos], np.int64)
    keep = ns >= ns[0] + int(a.start_s * 1e9)
    if a.max_s:
        keep &= ns < ns[0] + int((a.start_s + a.max_s) * 1e9)
    infos = [i for i, k in zip(infos, keep) if k]

    from lidarslam import io as lio
    from lidarslam.odometry import make_driver
    params = flat_params(a.params)
    params['lidar_topic'], params['imu_topic'] = LIDAR, IMU
    driver = make_driver(params)
    st = get_typestore(Stores.ROS2_JAZZY)
    T = st.types
    fields = [T['sensor_msgs/msg/PointField'](name=n, offset=POINT.fields[n][1], datatype=d, count=1)
              for n, d in (('x', 7), ('y', 7), ('z', 7), ('intensity', 7), ('ring', 4), ('t', 7))]
    v3, cov = T['geometry_msgs/msg/Vector3'], np.zeros(9)

    def header(us, frame):
        return T['std_msgs/msg/Header'](stamp=T['builtin_interfaces/msg/Time'](sec=int(us // 10**6),
                                                                              nanosec=int(us % 10**6) * 1000),
                                        frame_id=frame)

    rows = []

    def drain():
        for o in driver.take_outputs():
            rows.append([o['time_ns'], *o['pose']])

    first_us = int(Path(infos[0].filename).stem) // 1000 - 200000
    imu_i = int(np.searchsorted(imu_us, first_us))
    stats = {'lidar': 0, 'points': 0, 'imu': 0}

    def flush_imu(until_us):
        nonlocal imu_i
        while imu_i < len(imu_us) and imu_us[imu_i] <= until_us:
            r = ahrs[imu_i]
            driver.add_imu(lio.to_imu_sample(T['sensor_msgs/msg/Imu'](
                header=header(imu_us[imu_i], 'imu'),
                orientation=T['geometry_msgs/msg/Quaternion'](x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov,
                angular_velocity=v3(x=r[5], y=r[6], z=r[7]), angular_velocity_covariance=cov,
                linear_acceleration=v3(x=r[8], y=r[9], z=r[10]), linear_acceleration_covariance=cov)))
            stats['imu'] += 1
            imu_i += 1

    fstats = open(out / 'frame_stats.csv', 'w')
    fstats.write('stamp_us,points,median_range_m\n')
    t0 = time.time()
    with cf.ThreadPoolExecutor(a.jobs) as pool:
        window = a.jobs * 4
        futs = [pool.submit(member_bytes, url, i) for i in infos[:window]]
        for n, info in enumerate(infos):
            data = futs[n].result()
            futs[n] = None
            if n + window < len(infos):
                futs.append(pool.submit(member_bytes, url, infos[n + window]))
            o = scan_points(data, None if a.no_self_box else SELF_BOX)
            us = int(Path(info.filename).stem) // 1000
            rr = np.sqrt(o['x'].astype(np.float64) ** 2 + o['y'] ** 2 + o['z'] ** 2)
            fstats.write(f'{us},{len(o)},{float(np.median(rr)) if len(o) else 0:.3f}\n')
            flush_imu(us)
            driver.add_lidar(lio.to_packed_cloud(T['sensor_msgs/msg/PointCloud2'](
                header=header(us, 'lidar'), height=1, width=len(o), fields=fields, is_bigendian=False,
                point_step=POINT.itemsize, row_step=POINT.itemsize * len(o), data=o.view(np.uint8).ravel(),
                is_dense=True)))
            drain()
            stats['lidar'] += 1
            stats['points'] += len(o)
            if n % 1000 == 0:
                print(f'{n}/{len(infos)} {time.time() - t0:.0f} s', file=sys.stderr, flush=True)
    fstats.close()
    flush_imu(int(Path(infos[-1].filename).stem) // 1000 + 10**6)
    drain()
    driver.write_tum(str(out / 'odometry_tum.txt'))
    with (out / 'odometry.csv').open('w', newline='') as h:
        w = csv.writer(h)
        w.writerow(['time_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
        for r in rows:
            w.writerow([r[0], *(repr(float(v)) for v in r[1:])])
    stats['poses'] = len(rows)
    stats['dropped_trailing_frames'] = driver.pending_lidar_frames
    summary = {'sequence': a.seq, 'scans': len(infos), 'imu_offset_s': a.imu_offset_s, 'self_box': None if a.no_self_box else SELF_BOX, 'rig': rig, 'written': stats, 'wall_s': time.time() - t0}
    text = json.dumps(summary, indent=1)
    print(text)
    (out / 'summary.json').write_text(text + '\n')


if __name__ == '__main__':
    main()
