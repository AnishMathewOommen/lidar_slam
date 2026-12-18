#!/usr/bin/env python3
"""Build a map from calibrated PointCloud2, IMU and optional GNSS bag streams."""
from __future__ import annotations

import argparse
from collections import Counter
from contextlib import ExitStack, contextmanager
import heapq
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
import yaml

from lidarslam import io, mapping
from lidarslam.params import load_parameters

NSEC = 1_000_000_000
POINT_TIME_TYPES = {7: '<f4', 8: '<f8'}


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * NSEC + stamp.nanosec


def set_stamp(message, value):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(value, NSEC)


class FieldLog:
    """Read bag splits in record-time order and normalize acquisition timestamps."""

    def __init__(self, config, root, lidar_topic, imu_topic, gnss_topic, limit):
        self.lidar_topic = lidar_topic
        self.imu_topic = imu_topic
        self.gnss_topic = gnss_topic
        self.limit_ns = None if limit is None else round(limit * NSEC)
        self.sources = [
            ([(root / Path(p).expanduser()).resolve() for p in source['bags']], set(source['topics']))
            for source in config['sources']
        ]
        if not self.sources or any(not paths or not topics for paths, topics in self.sources):
            raise ValueError('Each source must specify at least one bag and topic')
        routes = Counter(topic for _, topics in self.sources for topic in topics)
        if any(count != 1 for count in routes.values()):
            raise ValueError('Assign each topic to one source and group its continuous splits there')
        self.lidar = config.get('lidar', {})
        self.imu = config.get('imu', {})
        self.gnss = config.get('gnss', {})
        self.anchors = {
            name: self.read_anchors(settings.get('clock_offset_anchors'), root)
            for name, settings in (('lidar', self.lidar), ('imu', self.imu))
        }
        self.last = {}
        self.counts = Counter()

    @staticmethod
    def read_anchors(value, root):
        if isinstance(value, str):
            value = json.loads((root / Path(value).expanduser()).read_text(encoding='utf-8'))
        if value is None:
            return None
        anchors = np.asarray(value, dtype=np.float64)
        if (anchors.ndim != 2 or anchors.shape[1] != 2 or not len(anchors)
                or not np.isfinite(anchors).all() or np.any(np.diff(anchors[:, 0]) <= 0)):
            raise ValueError('Clock correction needs sorted [stamp_seconds, additive_offset_seconds] pairs')
        return anchors

    def correct_clock(self, sensor, stamp):
        anchors = self.anchors[sensor]
        if anchors is None:
            return stamp
        offset = np.interp(stamp / NSEC, anchors[:, 0], anchors[:, 1])
        return stamp + round(float(offset) * NSEC)

    @contextmanager
    def open(self, _path, velodyne=None):
        if velodyne is not None:
            raise ValueError('Field replay expects PointCloud2 input')
        typestore = get_typestore(Stores.ROS2_JAZZY)
        with ExitStack() as stack:
            self.readers = []
            for paths, topics in self.sources:
                # AnyReader accepts multiple ROS 1 bags or exactly one ROS 2 bag directory.
                if all(path.suffix == '.bag' for path in paths):
                    groups = [paths]
                else:
                    groups = [[path] for path in paths]
                for group in groups:
                    reader = stack.enter_context(AnyReader(group, default_typestore=typestore))
                    self.readers.append((reader, topics))
            yield self

    def topics(self):
        counts = Counter()
        for reader, topics in self.readers:
            for name, topic in reader.topics.items():
                if name in topics:
                    counts[name, topic.msgtype] += topic.msgcount
        expected = {self.lidar_topic: io.POINT_CLOUD2, self.imu_topic: io.IMU}
        if self.gnss_topic:
            expected[self.gnss_topic] = io.NAV_SAT_FIX
        for name, msgtype in expected.items():
            if not counts[name, msgtype]:
                raise ValueError(f'Expected {name} ({msgtype}) in the configured inputs')
        return [io.TopicInfo(name, msgtype, count) for (name, msgtype), count in counts.items()]

    @staticmethod
    def stream(reader, topics):
        connections = [connection for connection in reader.connections if connection.topic in topics]
        if connections:
            for connection, time, payload in reader.messages(connections=connections):
                yield time, reader, connection, payload

    def records(self, topics):
        streams = [self.stream(reader, names.intersection(topics)) for reader, names in self.readers]
        start = None
        for time, reader, connection, payload in heapq.merge(*streams, key=lambda entry: entry[0]):
            if start is None:
                start = time
            if self.limit_ns is not None and time - start > self.limit_ns:
                break
            topic = connection.topic
            self.counts[topic] += 1
            msg = reader.deserialize(payload, connection.msgtype)
            if topic == self.lidar_topic:
                converted = self.cloud(msg)
            elif topic == self.imu_topic:
                converted = self.inertial(msg)
            else:
                converted = self.fix(msg)
            if converted is not None:
                self.counts[f'{topic}:used'] += 1
                yield io.Record(topic, time, converted)

    def increasing(self, topic, value, min_interval=0):
        previous = self.last.get(topic)
        if previous is not None and (value <= previous or value - previous < min_interval):
            self.counts[f'{topic}:short_or_nonincreasing_interval'] += 1
            return False
        self.last[topic] = value
        return True

    def cloud(self, msg):
        if not msg.width or msg.height != 1 or msg.is_bigendian or msg.row_step != msg.point_step * msg.width:
            self.counts['cloud_invalid_layout'] += 1
            return None
        fields = {field.name: field for field in msg.fields}
        time_field = fields.get(self.lidar.get('point_time_field', 'time'))
        if (time_field is None or time_field.datatype not in POINT_TIME_TYPES
                or any(axis not in fields or fields[axis].datatype != 7 for axis in 'xyz')):
            raise ValueError('Expected float32 XYZ and float per-point time in seconds')
        rows = msg.data.reshape(-1, msg.point_step)
        times = np.ndarray((msg.width,), dtype=POINT_TIME_TYPES[time_field.datatype],
                           buffer=rows, offset=time_field.offset, strides=(msg.point_step,))
        xyz = np.column_stack([
            np.ndarray((msg.width,), dtype='<f4', buffer=rows, offset=fields[axis].offset,
                       strides=(msg.point_step,)) for axis in 'xyz'
        ])
        minimum, maximum = self.lidar['sweep_span_seconds']
        valid_time = np.isfinite(times) & (times >= 0)
        duration = float(times[valid_time].max(initial=0.))
        if not minimum <= duration <= maximum:
            self.counts['cloud_invalid_duration'] += 1
            return None
        valid = valid_time & np.isfinite(xyz).all(axis=1)
        if 'exclude_box' in self.lidar:
            lower, upper = self.lidar['exclude_box']
            valid &= ~((xyz >= lower) & (xyz <= upper)).all(axis=1)
        if valid.sum() < self.lidar.get('min_points', 100):
            self.counts['cloud_too_few_points'] += 1
            return None

        start = self.correct_clock('lidar', stamp_ns(msg))
        if self.lidar.get('stamp_reference', 'end') == 'end':
            start -= round(self.lidar.get('nominal_sweep_seconds', duration) * NSEC)
        start += round(self.lidar.get('offset_seconds', 0.) * NSEC)
        end = start + round(duration * NSEC)
        if not self.increasing(self.lidar_topic, end, round(self.lidar.get('min_interval_seconds', 0.) * NSEC)):
            return None
        set_stamp(msg, start)
        time_field.name = 'time'
        if not valid.all():
            msg.data = rows[valid].ravel()
            msg.width = int(valid.sum())
            msg.row_step = msg.width * msg.point_step
        return io.to_packed_cloud(msg)

    def inertial(self, msg):
        imu = io.to_imu_sample(msg)
        if self.imu.get('convention', 'specific_force_flu') == 'linear_frd_ned':
            x, y, z, w = imu.orientation
            norm = x*x + y*y + z*z + w*w
            if not .9 < norm < 1.1:
                self.counts['imu_invalid_quaternion'] += 1
                return None
            # Up in body FLU, using the recorded body-FRD to world-NED orientation.
            up = np.array([-2*(x*z-w*y), 2*(y*z+w*x), norm-2*(x*x+y*y)])
            signs = np.array([1., -1., -1.])
            imu.linear_acceleration = (imu.linear_acceleration * signs
                                       + up * (self.imu['gravity_mps2'] / norm)).tolist()
            imu.angular_velocity = (imu.angular_velocity * signs).tolist()
        if not np.isfinite([*imu.linear_acceleration, *imu.angular_velocity]).all():
            self.counts['imu_nonfinite'] += 1
            return None
        value = self.correct_clock('imu', stamp_ns(msg))
        if not self.increasing(self.imu_topic, value):
            return None
        set_stamp(imu, value)
        return imu

    def fix(self, msg):
        covariance = np.asarray(msg.position_covariance)[[0, 4, 8]]
        if (msg.status.status < 0 or msg.position_covariance_type == 0
                or not np.isfinite([msg.latitude, msg.longitude, msg.altitude, *covariance]).all()
                or np.any(covariance <= 0) or max(covariance[:2]) > self.gnss.get('max_xy_variance_m2', 2.)):
            self.counts['gnss_rejected_quality'] += 1
            return None
        min_interval = round(self.gnss.get('min_interval_seconds', .16) * NSEC)
        if self.increasing(self.gnss_topic, stamp_ns(msg), min_interval):
            return io.to_nav_sat_fix(msg)
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, help='Replay profile YAML')
    parser.add_argument('--out', required=True, type=Path, help='New output directory')
    parser.add_argument('--limit-seconds', type=float, help='Bound the replay for a pilot run')
    args = parser.parse_args()
    config_path = args.config.resolve()
    root = config_path.parent
    config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    odom = load_parameters(root / Path(config['odometry_params']).expanduser())
    graph = load_parameters(root / Path(config['backend_params']).expanduser(), node='graph_based_slam')
    lidar = config['lidar']
    imu = config.get('imu', {})
    if lidar.get('stamp_reference', 'end') not in ('start', 'end'):
        parser.error('lidar.stamp_reference must be start or end')
    minimum, maximum = lidar['sweep_span_seconds']
    if not 0 < minimum <= maximum < float('inf'):
        parser.error('lidar.sweep_span_seconds must specify a positive, finite interval')
    if imu.get('convention', 'specific_force_flu') not in ('specific_force_flu', 'linear_frd_ned'):
        parser.error('Unsupported IMU convention')
    if args.limit_seconds is not None and not 0 < args.limit_seconds < float('inf'):
        parser.error('--limit-seconds must be finite and positive')
    replay = FieldLog(config, root, odom['lidar_topic'], odom['imu_topic'],
                      graph['gnss_topic'] if graph.get('use_gnss') else None, args.limit_seconds)
    with replay.open(config_path) as probe:
        probe.topics()
    odom['lidar_timestamps.force_relative'] = True
    args.out.mkdir(parents=True)
    (args.out / 'configuration.json').write_text(
        json.dumps({'profile': str(config_path), 'replay': config, 'odometry': odom, 'backend': graph},
                   indent=2) + '\n', encoding='utf-8')
    yaw_aligned = False

    def log(level, message):
        nonlocal yaw_aligned
        if message.startswith('GNSS yaw alignment applied:'):
            yaw_aligned = True
        print(f'[{level}] {message}', flush=True)

    try:
        result = mapping.run(config_path, odom, graph, args.out, log=log,
                             sensor_log_factory=replay.open)
    finally:
        (args.out / 'input_counts.json').write_text(
            json.dumps(replay.counts, indent=2) + '\n', encoding='utf-8')
    result['gnss_yaw_aligned'] = yaw_aligned
    (args.out / 'run_summary.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
