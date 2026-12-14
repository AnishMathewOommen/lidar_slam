#!/usr/bin/env python3
"""Write small rosbag2 test bags for the browser demo's reader and doctor (web/README.md).

From the first scans of an LSWC2 clip (web/make_clip.py) it writes a sqlite3 bag, an MCAP bag, a
deflated .zip of the sqlite3 bag, and a sqlite3 bag whose clouds have no per-point time (which the
doctor must reject), each with a Livox-style sensor_msgs/msg/PointCloud2
(float32 x/y/z, float64 absolute "timestamp" in ns) on /livox/lidar and sensor_msgs/msg/Imu on
/livox/imu, so web/rosbag2_reader_check.js can read them without the 517 MB recording.

With --gnss-reference TUM (the clip's trajectory, e.g. web/demo_reference.tum) it also writes
test_gnss: a sqlite3 bag of the first 100 scans with a sensor_msgs/msg/NavSatFix on /gnss/fix at
10 Hz, the reference positions turned by GNSS_YAW_DEG and placed at GNSS_ORIGIN, so the page's
GNSS alignment (docs/demo/georef.js) must find that yaw and origin. It also writes test_trouble
from those 100 scans, starting in a featureless corridor and with a 1 s gap, for the run report
(docs/demo/run_diagnostics.js, web/run_diagnostics_check.js), and test_velodyne: those 100 scans
as VLP-16 packets (velodyne_msgs/msg/VelodyneScan on /velodyne_packets; see vlp16_packets) for
web/velodyne_web.cpp, and test_ouster: those 100 scans as an ouster-ros cloud in os_lidar (turned 180 deg
and offset by OUSTER_LIDAR_TO_SENSOR), the IMU in os_imu, and the calibration on /ouster/metadata.

It also writes ROS 1 bags of the same scans (test_ros1_bz2.bag, test_ros1_lz4.bag, and
test_ros1_livox.bag with livox_ros_driver/msg/CustomMsg) for docs/demo/ros1_bag.js, and test_livox: the same scans as livox_ros_driver2/msg/CustomMsg (the Livox driver's
xfer_format 1), each point's offset_time in ns from the header stamp, which the page reads as
PointCloud2 (docs/demo/rosbag2_reader.js decodeLivoxCustomMsg).

  python3 web/make_test_bag.py CLIP.lswc2.gz OUT_DIR [--scans N] [--gnss-reference TUM]
"""

import argparse
import gzip
import json
import math
import struct
import zipfile
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Writer as Writer1
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

def livox_msgs(package: str) -> dict:
    """The Livox driver's CustomMsg/CustomPoint definitions (livox_ros_driver2, or livox_ros_driver in ROS 1)."""
    return {
        f'{package}/msg/CustomPoint': (
            'uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n'),
        f'{package}/msg/CustomMsg': (
            'std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\n'
            f'{package}/CustomPoint[] points\n'),
    }


VELODYNE_MSGS = {  # lidarslam_core/python/lidarslam/velodyne.py
    'velodyne_msgs/msg/VelodynePacket': 'builtin_interfaces/Time stamp\nuint8[1206] data\n',
    'velodyne_msgs/msg/VelodyneScan': 'std_msgs/Header header\nvelodyne_msgs/VelodynePacket[] packets\n',
}
VLP16_CALIBRATION = (Path(__file__).resolve().parents[1] / 'lidarslam_core' / 'third_party' /
                     'velodyne_pointcloud' / 'params' / 'VLP16db.yaml')


def vlp16_packets(scan_ns: int, xyz) -> list:
    """One 10 Hz VLP-16 revolution (75 packets) seeing the scan's points: each point goes to the
    0.2 deg firing slot of its azimuth and the laser nearest its elevation (kept within 1 deg), at
    2 mm range units; packet stamps advance 1.327 ms (12 blocks of 110.592 us) from the scan
    stamp. Returns [(stamp_ns, 1206 bytes)]."""
    import struct
    import yaml
    vert = np.array([laser['vert_correction'] for laser in
                     sorted(yaml.safe_load(VLP16_CALIBRATION.read_text())['lasers'], key=lambda x: x['laser_id'])])
    x, y, z = (xyz[:, k].astype(np.float64) for k in range(3))
    dist = np.sqrt(x * x + y * y + z * z)
    azimuth = np.degrees(np.arctan2(-y, x)) % 360.0
    elevation = np.arctan2(z, np.hypot(x, y))
    laser = np.argmin(np.abs(elevation[:, None] - vert[None, :]), axis=1)
    keep = (np.abs(elevation - vert[laser]) < np.radians(1.0)) & (dist > 1.0) & (dist < 130.0)
    slot = np.round(azimuth / 0.2).astype(np.int64) % 1800
    grid = np.zeros((1800, 16), np.uint16)
    for i in np.flatnonzero(keep)[np.argsort(-dist[keep])]:  # nearest wins a shared slot
        grid[slot[i], laser[i]] = min(65535, int(round(dist[i] / 0.002)))
    packets = []
    for p in range(75):
        data = bytearray()
        for b in range(12):
            block = p * 12 + b
            data += struct.pack('<HH', 0xEEFF, (block * 40) % 36000)
            for firing in range(2):
                for dsr in range(16):
                    units = int(grid[block * 2 + firing, dsr])
                    data += struct.pack('<HB', units, 100 if units else 0)
        data += struct.pack('<IBB', 0, 0x37, 0x22)  # timestamp, strongest return, VLP-16
        packets.append((scan_ns + round(p * 12 * 110.592e3), bytes(data)))
    return packets


# An Ouster OS1's factory calibration as ouster-ros publishes it on /ouster/metadata (row-major
# 4x4, mm): the LiDAR turned 180 deg about z, 36.18 mm up; the IMU offset in the sensor frame.
OUSTER_LIDAR_TO_SENSOR = [-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 36.18, 0, 0, 0, 1]
OUSTER_IMU_TO_SENSOR = [1, 0, 0, 6.253, 0, 1, 0, -11.775, 0, 0, 1, 7.645, 0, 0, 0, 1]


def ouster_cloud(xyz, t, header_ns):
    """The scan as an ouster-ros cloud in os_lidar: the clip's points are taken as seen from the IMU
    (os_imu, which the clip's LiDAR coincides with), moved into os_sensor and then os_lidar by the
    calibration above; fields as ouster-ros's: x y z, t (uint32 ns from the stamp), reflectivity,
    ring, ambient, range."""
    lidar = np.array(OUSTER_LIDAR_TO_SENSOR, float).reshape(4, 4)
    imu = np.array(OUSTER_IMU_TO_SENSOR, float).reshape(4, 4)
    p_sensor = xyz.astype(np.float64) + imu[:3, 3] / 1000.0
    p_lidar = (p_sensor - lidar[:3, 3] / 1000.0) @ lidar[:3, :3]  # R^T (p - t), row vectors
    dtype = [('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('pad', '<f4'), ('t', '<u4'), ('reflectivity', '<u2'),
             ('ring', '<u2'), ('ambient', '<u2'), ('pad2', '<u2'), ('range', '<u4')]
    rec = np.zeros(len(xyz), dtype=dtype)
    rec['x'], rec['y'], rec['z'] = p_lidar[:, 0], p_lidar[:, 1], p_lidar[:, 2]
    rec['t'] = np.clip(np.round(t - header_ns), 0, 2**32 - 1).astype(np.uint32)
    rec['range'] = (np.linalg.norm(p_lidar, axis=1) * 1000).astype(np.uint32)
    layout = (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('t', 16, 6), ('reflectivity', 20, 4), ('ring', 22, 4),
              ('ambient', 24, 4), ('range', 28, 6))
    return rec, layout


class BagOut:
    """A rosbag2 writer, or a ROS 1 .bag writer (ros1_compression: 'none', 'bz2' or 'lz4')."""

    def __init__(self, out: Path, storage, ros1_compression=None):
        self.ros1 = ros1_compression is not None
        self.store = get_typestore(Stores.ROS1_NOETIC if self.ros1 else Stores.ROS2_HUMBLE)
        self.livox = 'livox_ros_driver' if self.ros1 else 'livox_ros_driver2'
        for name, text in {**livox_msgs(self.livox), **VELODYNE_MSGS}.items():
            self.store.register(get_types_from_msg(text, name))
        if self.ros1:
            self.writer = Writer1(out.with_suffix('.bag'))
            if ros1_compression != 'none':
                fmt = {'bz2': Writer1.CompressionFormat.BZ2, 'lz4': Writer1.CompressionFormat.LZ4}[ros1_compression]
                self.writer.set_compression(fmt)
        else:
            self.writer = Writer(out, version=8, storage_plugin=storage)

    def __enter__(self):
        self.writer.open()
        return self

    def __exit__(self, *exc):
        self.writer.close()

    def header(self, s, ns, frame_id):
        Header = self.store.types['std_msgs/msg/Header']
        Time = self.store.types['builtin_interfaces/msg/Time']
        extra = {'seq': 0} if self.ros1 else {}
        return Header(stamp=Time(sec=s, nanosec=ns), frame_id=frame_id, **extra)

    def add(self, topic, msgtype):
        return self.writer.add_connection(topic, msgtype, typestore=self.store)

    def write(self, connection, stamp, msg):
        serialize = self.store.serialize_ros1 if self.ros1 else self.store.serialize_cdr
        self.writer.write(connection, stamp, serialize(msg, msg.__msgtype__))


# Where the synthetic GNSS bag is (Tokyo Station) and how its ENU frame is turned from the
# odometry's (web/georef_check.mjs expects these).
GNSS_ORIGIN = (35.681236, 139.767125, 40.0)
GNSS_YAW_DEG = 30.0


def enu_to_geodetic(east: float, north: float, up: float, origin=GNSS_ORIGIN):
    """Inverse of graph_based_slam's geodeticToEnu (gnss_geometry.hpp) about origin."""
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = 2.0 * f - f * f
    lat0 = math.radians(origin[0])
    curvature = 1.0 - e2 * math.sin(lat0) ** 2
    prime = a / math.sqrt(curvature)
    meridian = a * (1.0 - e2) / curvature ** 1.5
    return (origin[0] + math.degrees(north / meridian),
            origin[1] + math.degrees(east / (prime * math.cos(lat0))),
            origin[2] + up)


def gnss_fixes(reference: Path, t_end_ns: int):
    """Return 10 Hz NavSatFix samples (sec, nsec, lat, lon, alt) of the reference trajectory.

    The positions are turned by GNSS_YAW_DEG about the first pose, which lands on GNSS_ORIGIN.
    """
    rows = [[float(v) for v in line.split()[:4]] for line in reference.read_text().splitlines()
            if line.strip() and not line.startswith('#')]
    yaw = math.radians(GNSS_YAW_DEG)
    x0, y0, z0 = rows[0][1:4]
    fixes = []
    for t, x, y, z in rows:
        ns = int(round(t * 1e9))
        if ns > t_end_ns:
            break
        dx, dy = x - x0, y - y0
        east = math.cos(yaw) * dx - math.sin(yaw) * dy
        north = math.sin(yaw) * dx + math.cos(yaw) * dy
        fixes.append((ns // 1_000_000_000, ns % 1_000_000_000, *enu_to_geodetic(east, north, z - z0)))
    return fixes


def read_clip(path: Path, max_scans: int):
    blob = gzip.open(path).read()
    json_len = struct.unpack_from('<I', blob, 8)[0]
    header = json.loads(blob[12:12 + json_len])
    off = 12 + json_len
    imus = []
    for _ in range(header['n_imu']):
        sec, nsec = struct.unpack_from('<iI', blob, off)
        imus.append((sec, nsec, struct.unpack_from('<6d', blob, off + 8)))
        off += 56
    scans = []
    for _ in range(min(max_scans, header['n_scans'])):
        sec, nsec, n = struct.unpack_from('<iII', blob, off)
        off += 12
        cols = []
        for _ in range(4):
            z = np.frombuffer(blob, '<u2', n, off).astype(np.int32)
            off += 2 * n
            cols.append(np.cumsum((z >> 1) ^ -(z & 1)))
        xyz = np.stack(cols[:3], 1).astype(np.float32) * 0.01
        stamps = (sec * 1_000_000_000 + nsec) + cols[3].astype(np.float64) * 2000.0
        scans.append((sec, nsec, xyz, stamps))
    last = scans[-1][0] * 1_000_000_000 + scans[-1][1] + 200_000_000
    imus = [m for m in imus if m[0] * 1_000_000_000 + m[1] <= last]
    return imus, scans


def write_bag(out: Path, storage: StoragePlugin, imus, scans, point_time: bool = True, gnss=(),
              livox: bool = False, ros1_compression=None, velodyne: bool = False, ouster: bool = False) -> None:
    bag = BagOut(out, storage, ros1_compression)
    store = bag.store
    Imu = store.types['sensor_msgs/msg/Imu']
    PointCloud2 = store.types['sensor_msgs/msg/PointCloud2']
    PointField = store.types['sensor_msgs/msg/PointField']
    Vector3 = store.types['geometry_msgs/msg/Vector3']
    Quaternion = store.types['geometry_msgs/msg/Quaternion']
    NavSatFix = store.types['sensor_msgs/msg/NavSatFix']
    NavSatStatus = store.types['sensor_msgs/msg/NavSatStatus']
    layout = (('x', 0, 7), ('y', 4, 7), ('z', 8, 7)) + ((('timestamp', 12, 8),) if point_time else ())
    fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in layout]
    events = [(s * 1_000_000_000 + ns, 'imu', (s, ns, v)) for s, ns, v in imus]
    events += [(s * 1_000_000_000 + ns, 'lidar', (s, ns, xyz, t)) for s, ns, xyz, t in scans]
    events += [(s * 1_000_000_000 + ns, 'gnss', (s, ns, lat, lon, alt)) for s, ns, lat, lon, alt in gnss]
    events.sort(key=lambda e: e[0])
    with bag:
        lidar_type = (f'{bag.livox}/msg/CustomMsg' if livox else
                      'velodyne_msgs/msg/VelodyneScan' if velodyne else PointCloud2.__msgtype__)
        lidar = bag.add('/velodyne_packets' if velodyne else '/ouster/points' if ouster else '/livox/lidar', lidar_type)
        imu = bag.add('/ouster/imu' if ouster else '/livox/imu', Imu.__msgtype__)
        if ouster:
            import json
            String = store.types['std_msgs/msg/String']
            meta = bag.add('/ouster/metadata', String.__msgtype__)
            text = json.dumps({'sensor_info': {'prod_line': 'OS-1-64'},
                               'lidar_intrinsics': {'lidar_to_sensor_transform': OUSTER_LIDAR_TO_SENSOR},
                               'imu_intrinsics': {'imu_to_sensor_transform': OUSTER_IMU_TO_SENSOR}})
            bag.write(meta, events[0][0] - 1, String(data=text))
        fix = bag.add('/gnss/fix', NavSatFix.__msgtype__) if gnss else None
        covariance = np.array([0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0009])
        zero9 = np.zeros(9)
        for stamp, kind, data in events:
            if kind == 'gnss':
                s, ns, lat, lon, alt = data
                msg = NavSatFix(header=bag.header(s, ns, 'gnss'),
                                status=NavSatStatus(status=2, service=1), latitude=lat, longitude=lon,
                                altitude=alt, position_covariance=covariance, position_covariance_type=2)
                bag.write(fix, stamp, msg)
            elif kind == 'imu':
                s, ns, v = data
                msg = Imu(header=bag.header(s, ns, 'os_imu' if ouster else 'livox_frame'),
                          orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=zero9,
                          angular_velocity=Vector3(x=v[3], y=v[4], z=v[5]), angular_velocity_covariance=zero9,
                          linear_acceleration=Vector3(x=v[0], y=v[1], z=v[2]),
                          linear_acceleration_covariance=zero9)
                bag.write(imu, stamp, msg)
            elif velodyne:
                s, ns, xyz, t = data
                Packet = store.types['velodyne_msgs/msg/VelodynePacket']
                Scan = store.types['velodyne_msgs/msg/VelodyneScan']
                Time = store.types['builtin_interfaces/msg/Time']
                packets = [Packet(stamp=Time(sec=ps // 1_000_000_000, nanosec=ps % 1_000_000_000),
                                  data=np.frombuffer(pd, np.uint8))
                           for ps, pd in vlp16_packets(s * 1_000_000_000 + ns, xyz)]
                bag.write(lidar, stamp, Scan(header=bag.header(s, ns, 'velodyne'), packets=packets))
            elif livox:
                s, ns, xyz, t = data
                write_livox(bag, lidar, bag.header(s, ns, 'livox_frame'), s * 1_000_000_000 + ns, xyz, t, stamp)
            elif ouster:
                s, ns, xyz, t = data
                rec, layout = ouster_cloud(xyz, t, s * 1_000_000_000 + ns)
                step = rec.dtype.itemsize
                ofields = [PointField(name=n, offset=o, datatype=dt, count=1) for n, o, dt in layout]
                msg = PointCloud2(header=bag.header(s, ns, 'os_lidar'), height=1, width=len(rec), fields=ofields,
                                  is_bigendian=False, point_step=step, row_step=step * len(rec),
                                  data=np.frombuffer(rec.tobytes(), np.uint8), is_dense=True)
                bag.write(lidar, stamp, msg)
            else:
                s, ns, xyz, t = data
                dtype = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')] + ([('timestamp', '<f8')] if point_time else [])
                rec = np.zeros(len(xyz), dtype=dtype)
                rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
                if point_time:
                    rec['timestamp'] = t
                step = rec.dtype.itemsize
                msg = PointCloud2(header=bag.header(s, ns, 'livox_frame'),
                                  height=1, width=len(rec), fields=fields, is_bigendian=False,
                                  point_step=step, row_step=step * len(rec),
                                  data=np.frombuffer(rec.tobytes(), np.uint8), is_dense=True)
                bag.write(lidar, stamp, msg)


def quat_to_matrix(q):
    """Rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def trouble(imus, scans, reference: Path):
    """The run report's test case: the first 20 scans see only a featureless corridor fixed in the
    world along the direction of travel (two walls, floor and ceiling, uniform along it: the
    position along it cannot be measured), placed with the reference trajectory; and 1 s of data
    after scan 70 is missing."""
    ref = np.array([[float(v) for v in line.split()[:8]] for line in reference.read_text().splitlines()
                    if line.strip() and not line.startswith('#')])
    heading = ref[20, 1:3] - ref[0, 1:3]
    axis = np.array([*heading / np.linalg.norm(heading), 0.0])
    side = np.array([-axis[1], axis[0], 0.0])
    origin = ref[0, 1:4]
    rng = np.random.default_rng(3)
    out = []
    for k, (s, ns, xyz, t) in enumerate(scans):
        if k < 20:
            pose = ref[np.argmin(np.abs(ref[:, 0] - (s + ns * 1e-9)))]
            n = len(xyz)
            along = (pose[1:4] - origin) @ axis + rng.uniform(-15, 15, n)
            lateral = rng.uniform(-1.5, 1.5, n)
            up = rng.uniform(-0.8, 2.2, n)
            wall = rng.integers(0, 4, n)
            lateral[wall == 0], lateral[wall == 1] = -1.5, 1.5
            up[wall == 2], up[wall == 3] = -0.8, 2.2
            world = origin + along[:, None] * axis + lateral[:, None] * side + up[:, None] * np.array([0, 0, 1.0])
            xyz = ((world - pose[1:4]) @ quat_to_matrix(pose[4:8])).astype(np.float32)
        out.append((s, ns, xyz, t))
    gap_start = out[70][0] * 1_000_000_000 + out[70][1] + 50_000_000
    gap_end = gap_start + 1_000_000_000
    inside = lambda s, ns: gap_start < s * 1_000_000_000 + ns < gap_end  # noqa: E731
    return ([m for m in imus if not inside(m[0], m[1])], [m for m in out if not inside(m[0], m[1])])


def write_livox(bag, connection, header, header_ns, xyz, t, stamp) -> None:
    """Write one scan as the Livox driver's CustomMsg (offset_time from the header stamp)."""
    CustomMsg = bag.store.types[f'{bag.livox}/msg/CustomMsg']
    CustomPoint = bag.store.types[f'{bag.livox}/msg/CustomPoint']
    offsets = np.round(t - header_ns).astype(np.int64)
    assert offsets.min() >= 0, 'points before the scan stamp'
    points = [CustomPoint(offset_time=int(o), x=float(p[0]), y=float(p[1]), z=float(p[2]),
                          reflectivity=k % 256, tag=0x10, line=k % 4)
              for k, (o, p) in enumerate(zip(offsets, xyz))]
    msg = CustomMsg(header=header, timebase=header_ns, point_num=len(points), lidar_id=0,
                    rsvd=np.zeros(3, np.uint8), points=points)
    bag.write(connection, stamp, msg)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('clip')
    parser.add_argument('out_dir')
    parser.add_argument('--scans', type=int, default=40)
    parser.add_argument('--gnss-reference', type=Path, help='TUM trajectory of the clip; writes test_gnss')
    args = parser.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    imus, scans = read_clip(Path(args.clip), args.scans)
    write_bag(out / 'test_sqlite3', StoragePlugin.SQLITE3, imus, scans)
    write_bag(out / 'test_mcap', StoragePlugin.MCAP, imus, scans)
    write_bag(out / 'test_no_point_time', StoragePlugin.SQLITE3, imus, scans, point_time=False)
    write_bag(out / 'test_livox', StoragePlugin.SQLITE3, imus, scans, livox=True)
    # ROS 1 bags: bzip2 and LZ4 chunks, and Livox CustomMsg (livox_ros_driver) uncompressed.
    write_bag(out / 'test_ros1_bz2', None, imus, scans, ros1_compression='bz2')
    write_bag(out / 'test_ros1_lz4', None, imus, scans, ros1_compression='lz4')
    write_bag(out / 'test_ros1_livox', None, imus, scans, livox=True, ros1_compression='none')
    with zipfile.ZipFile(out / 'test_sqlite3.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted((out / 'test_sqlite3').iterdir()):
            z.write(f, f'test_sqlite3/{f.name}')
    report = {'scans': len(scans), 'imu': len(imus)}
    if args.gnss_reference:
        imus, scans = read_clip(Path(args.clip), 100)
        last = scans[-1][0] * 1_000_000_000 + scans[-1][1]
        fixes = gnss_fixes(args.gnss_reference, last)
        write_bag(out / 'test_gnss', StoragePlugin.SQLITE3, imus, scans, gnss=fixes)
        report['gnss'] = {'scans': len(scans), 'fixes': len(fixes)}
        t_imus, t_scans = trouble(imus, scans, args.gnss_reference)
        write_bag(out / 'test_trouble', StoragePlugin.SQLITE3, t_imus, t_scans)
        write_bag(out / 'test_velodyne', StoragePlugin.SQLITE3, imus, scans, velodyne=True)
        write_bag(out / 'test_ouster', StoragePlugin.SQLITE3, imus, scans, ouster=True)
        report['trouble'] = {'scans': len(t_scans)}
    print(json.dumps(report))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
