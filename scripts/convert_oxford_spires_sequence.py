#!/usr/bin/env python3
"""Oxford Spires raw LiDAR and IMU to a ROS 2 bag, without ROS 2 (rosbags).

  convert_oxford_spires_sequence.py SEQUENCE OUT_BAG [--workers N] [--point-step K]

SEQUENCE is a sequence name of the Oxford Spires dataset on Hugging Face (ori-drs/
oxford_spires_dataset, CC BY-NC-SA 4.0), for example 2024-03-15-bodleian-library-01. As
bench_report/scripts/oxford_to_ros2.py, but with no ROS 2 installation: raw/imu.csv and
raw/lidar-clouds.zip are read over HTTP range requests (the archive is not stored), every scan's
CRC-32 is checked, and the bag (zstd per message) holds
  /hesai/pandar                sensor_msgs/PointCloud2, frame pandar: x y z intensity t (float32),
                               t in seconds since the header stamp, the scan's earliest point;
  /alphasense_driver_ros/imu   sensor_msgs/Imu, frame imu_sensor_frame.
A scan is stored at its last point time, an IMU sample at its stamp. ``--point-step K`` keeps
every K-th point. Only LiDAR and IMU are read; no ground truth.
"""
import argparse
import concurrent.futures
import csv
import io
import struct
import subprocess
import sys
import zlib
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import CompressionFormat, CompressionMode, Writer
from rosbags.typesys import Stores, get_typestore

BASE = 'https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main/sequences'
URL = ''


def fetch(start, end):
    for _ in range(5):
        r = subprocess.run(['curl', '-sS', '-L', '--fail', '-m', '300', '-r', f'{start}-{end}', URL],
                           capture_output=True)
        if r.returncode == 0 and len(r.stdout) == end - start + 1:
            return r.stdout
    raise RuntimeError(f'range {start}-{end} failed: {r.stderr[-300:]}')


def archive_size():
    r = subprocess.run(['curl', '-sS', '-L', '-I', '-m', '120', URL], capture_output=True, text=True, check=True)
    sizes = [int(line.split(':', 1)[1]) for line in r.stdout.splitlines() if line.lower().startswith('content-length')]
    return sizes[-1]


def central_directory(size):
    tail = fetch(size - 65536, size - 1)
    i = tail.rfind(b'PK\x05\x06')
    _, _, _, _, entries, cd_size, cd_off, _ = struct.unpack('<IHHHHIIH', tail[i:i + 22])
    if 0xFFFFFFFF in (cd_size, cd_off) or entries == 0xFFFF:
        # ZIP64 (an archive past 4 GiB): the locator just before the end record gives the ZIP64 end record
        j = tail.rfind(b'PK\x06\x07', 0, i)
        z64_off = struct.unpack('<Q', tail[j + 8:j + 16])[0]
        z64 = fetch(z64_off, z64_off + 55)
        assert z64[:4] == b'PK\x06\x06', z64[:4]
        entries, cd_size, cd_off = struct.unpack('<QQQ', z64[32:56])
    cd = fetch(cd_off, cd_off + cd_size - 1)
    members, pos = [], 0
    while pos + 46 <= len(cd) and cd[pos:pos + 4] == b'PK\x01\x02':
        method = struct.unpack('<H', cd[pos + 10:pos + 12])[0]
        crc, csize, usize = struct.unpack('<III', cd[pos + 16:pos + 28])
        n, m, k = struct.unpack('<HHH', cd[pos + 28:pos + 34])
        offset = struct.unpack('<I', cd[pos + 42:pos + 46])[0]
        name = cd[pos + 46:pos + 46 + n].decode()
        # ZIP64 extra field (id 1): the 64-bit sizes and offset, in this order, of the fields set to 0xFFFFFFFF
        extra, e = cd[pos + 46 + n:pos + 46 + n + m], 0
        while e + 4 <= len(extra):
            eid, elen = struct.unpack('<HH', extra[e:e + 4])
            if eid == 1:
                vals, v = extra[e + 4:e + 4 + elen], 0
                if usize == 0xFFFFFFFF:
                    usize, v = struct.unpack('<Q', vals[v:v + 8])[0], v + 8
                if csize == 0xFFFFFFFF:
                    csize, v = struct.unpack('<Q', vals[v:v + 8])[0], v + 8
                if offset == 0xFFFFFFFF:
                    offset = struct.unpack('<Q', vals[v:v + 8])[0]
            e += 4 + elen
        if name.endswith('.pcd'):
            members.append((name, method, crc, csize, usize, offset))
        pos += 46 + n + m + k
    assert len(members) == entries - 1, (len(members), entries)
    return sorted(members, key=lambda e: e[0])


def load_member(member):
    name, method, crc, csize, usize, offset = member
    blob = fetch(offset, offset + 30 + 512 + csize - 1)
    n, m = struct.unpack('<HH', blob[26:30])
    start = 30 + n + m
    if start + csize > len(blob):
        blob = fetch(offset, offset + start + csize - 1)
    data = blob[start:start + csize]
    raw = zlib.decompress(data, -15) if method == 8 else data
    if len(raw) != usize or (zlib.crc32(raw) & 0xFFFFFFFF) != crc:
        raise RuntimeError(f'{name}: size or CRC-32 mismatch')
    return name, raw


def parse_pcd(raw):
    end = raw.index(b'\nDATA ') + 1
    header = {}
    for line in raw[:end].decode('latin1').splitlines():
        if line and not line.startswith('#'):
            key, *vals = line.split()
            header[key] = vals
    data_line_end = raw.index(b'\n', end)
    assert raw[end:data_line_end].split()[1] == b'binary', raw[end:data_line_end]
    kinds = {('F', '4'): 'f4', ('F', '8'): 'f8', ('U', '1'): 'u1', ('U', '2'): 'u2', ('U', '4'): 'u4'}
    fields, offset = [], 0
    for idx, (name, size, typ, count) in enumerate(zip(header['FIELDS'], header['SIZE'], header['TYPE'],
                                                      header['COUNT'])):
        dt = kinds[(typ, size)]
        label = name if name != '_' else f'_pad{idx}'
        fields.append((label, dt if count == '1' else (dt, int(count))))
    dtype = np.dtype(fields)
    points = int(header['POINTS'][0])
    return np.frombuffer(raw, dtype=dtype, count=points, offset=data_line_end + 1)


def header(types, ns, frame):
    return types['std_msgs/msg/Header'](
        stamp=types['builtin_interfaces/msg/Time'](sec=int(ns // 1_000_000_000),
                                                   nanosec=int(ns % 1_000_000_000)),
        frame_id=frame)


def cloud_message(types, pcd, step):
    pcd = pcd[::step]
    t_ns = np.round(pcd['timestamp'] * 1e9).astype(np.int64)
    t0 = int(t_ns.min())
    out = np.empty(len(pcd), dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('intensity', 'f4'),
                                    ('t', 'f4')])
    out['x'], out['y'], out['z'], out['intensity'] = pcd['x'], pcd['y'], pcd['z'], pcd['intensity']
    out['t'] = ((t_ns - t0) * 1e-9).astype(np.float32)
    field = types['sensor_msgs/msg/PointField']
    fields = [field(name=n, offset=4 * i, datatype=7, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'intensity', 't'))]
    message = types['sensor_msgs/msg/PointCloud2'](
        header=header(types, t0, 'pandar'), height=1, width=len(out), fields=fields,
        is_bigendian=False, point_step=20, row_step=20 * len(out),
        data=np.frombuffer(out.tobytes(), dtype=np.uint8), is_dense=True)
    return message, int(t_ns.max())


def imu_messages(types, text):
    vector = types['geometry_msgs/msg/Vector3']
    zero = np.zeros(9)
    for row in csv.DictReader(io.StringIO(text)):
        ns = int(row['secs']) * 1_000_000_000 + int(row['nsecs'])
        yield ns, types['sensor_msgs/msg/Imu'](
            header=header(types, ns, 'imu_sensor_frame'),
            orientation=types['geometry_msgs/msg/Quaternion'](x=0., y=0., z=0., w=1.),
            orientation_covariance=np.r_[-1., zero[1:]],
            angular_velocity=vector(x=float(row['ang_vel_x']), y=float(row['ang_vel_y']),
                                    z=float(row['ang_vel_z'])),
            angular_velocity_covariance=zero,
            linear_acceleration=vector(x=float(row['acc_x']), y=float(row['acc_y']),
                                       z=float(row['acc_z'])),
            linear_acceleration_covariance=zero)


def main() -> int:
    global URL
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('sequence')
    parser.add_argument('out_dir', type=Path)
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--point-step', type=int, default=1)
    parser.add_argument('--limit', type=int, default=0, help='convert only the first N scans')
    args = parser.parse_args()
    if not all(c.isalnum() or c in '-_' for c in args.sequence):
        raise SystemExit(f'not a sequence name: {args.sequence}')
    imu_text = subprocess.run(['curl', '-sS', '-L', '--fail', '-m', '600',
                               f'{BASE}/{args.sequence}/raw/imu.csv'],
                              capture_output=True, check=True, text=True).stdout
    URL = f'{BASE}/{args.sequence}/raw/lidar-clouds.zip'
    size = archive_size()
    members = central_directory(size)
    if args.limit:
        members = members[:args.limit]
    print(f'archive {size} bytes, {len(members)} scans', flush=True)
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    types = typestore.types
    writer = Writer(args.out_dir, version=8)
    writer.set_compression(CompressionMode.MESSAGE, CompressionFormat.ZSTD)
    writer.open()
    lidar = writer.add_connection('/hesai/pandar', 'sensor_msgs/msg/PointCloud2',
                                  typestore=typestore)
    imu_topic = writer.add_connection('/alphasense_driver_ros/imu', 'sensor_msgs/msg/Imu',
                                      typestore=typestore)
    imu = imu_messages(types, imu_text)
    pending = next(imu, None)
    written_imu = written_scans = points = 0
    last_scan_end = -1
    with concurrent.futures.ThreadPoolExecutor(args.workers) as pool:
        for begin in range(0, len(members), 4 * args.workers):
            for name, raw in pool.map(load_member, members[begin:begin + 4 * args.workers]):
                message, end_ns = cloud_message(types, parse_pcd(raw), args.point_step)
                if end_ns <= last_scan_end:
                    raise RuntimeError(f'{name}: scans out of order')
                last_scan_end = end_ns
                while pending is not None and pending[0] <= end_ns:
                    writer.write(imu_topic, pending[0],
                                 typestore.serialize_cdr(pending[1], 'sensor_msgs/msg/Imu'))
                    written_imu += 1
                    pending = next(imu, None)
                writer.write(lidar, end_ns,
                             typestore.serialize_cdr(message, 'sensor_msgs/msg/PointCloud2'))
                written_scans += 1
                points += message.width
            print(f'{written_scans}/{len(members)} scans, {written_imu} imu', flush=True)
    while pending is not None:
        writer.write(imu_topic, pending[0],
                     typestore.serialize_cdr(pending[1], 'sensor_msgs/msg/Imu'))
        written_imu += 1
        pending = next(imu, None)
    writer.close()
    print(f'done: {written_scans} scans, {points} points, {written_imu} imu samples', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
