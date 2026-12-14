"""The LiDAR and IMU extrinsics of an Ouster bag from its own calibration.

ouster-ros records the sensor's factory calibration as JSON on ``/ouster/metadata``
(``std_msgs/msg/String``): ``lidar_to_sensor_transform`` and ``imu_to_sensor_transform``, row-major
4x4 with millimetres, at the top level (older firmware) or under ``lidar_intrinsics`` /
``imu_intrinsics``. This turns them into RKO-LIO's ``extrinsic_*2base_quat_xyzw_xyz`` about the
``os_sensor`` frame: a cloud in ``os_sensor`` needs no LiDAR extrinsic, one in ``os_lidar`` gets
``lidar_to_sensor``, an IMU in ``os_imu`` gets ``imu_to_sensor``. The browser app does the same
(``docs/demo/sensor_presets.js`` ``ousterExtrinsics``).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

STRING = 'std_msgs/msg/String'
LIDAR_EXTRINSIC = 'extrinsic_lidar2base_quat_xyzw_xyz'
IMU_EXTRINSIC = 'extrinsic_imu2base_quat_xyzw_xyz'


def _quat_xyzw_xyz(t: list[float]) -> list[float]:
    """Row-major 4x4 (translation in mm) -> [qx, qy, qz, qw, x, y, z] (m)."""
    def r(i: int, j: int) -> float:
        return float(t[i * 4 + j])
    trace = r(0, 0) + r(1, 1) + r(2, 2)
    if trace > 0:
        s = math.sqrt(trace + 1) * 2
        qw, qx, qy, qz = s / 4, (r(2, 1) - r(1, 2)) / s, (r(0, 2) - r(2, 0)) / s, (r(1, 0) - r(0, 1)) / s
    elif r(0, 0) > r(1, 1) and r(0, 0) > r(2, 2):
        s = math.sqrt(1 + r(0, 0) - r(1, 1) - r(2, 2)) * 2
        qw, qx, qy, qz = (r(2, 1) - r(1, 2)) / s, s / 4, (r(0, 1) + r(1, 0)) / s, (r(0, 2) + r(2, 0)) / s
    elif r(1, 1) > r(2, 2):
        s = math.sqrt(1 + r(1, 1) - r(0, 0) - r(2, 2)) * 2
        qw, qx, qy, qz = (r(0, 2) - r(2, 0)) / s, (r(0, 1) + r(1, 0)) / s, s / 4, (r(1, 2) + r(2, 1)) / s
    else:
        s = math.sqrt(1 + r(2, 2) - r(0, 0) - r(1, 1)) * 2
        qw, qx, qy, qz = (r(1, 0) - r(0, 1)) / s, (r(0, 2) + r(2, 0)) / s, (r(1, 2) + r(2, 1)) / s, s / 4
    return [round(v, 9) + 0.0 for v in (qx, qy, qz, qw, r(0, 3) / 1000, r(1, 3) / 1000, r(2, 3) / 1000)]


def extrinsics_from_metadata(text: str, lidar_frame: str, imu_frame: str) -> dict[str, Any] | None:
    """Return ``{'lidar': [...], 'imu': [...], 'base': 'os_sensor'}``.

    None when the frames are not Ouster's or the transforms are missing.
    """
    try:
        meta = json.loads(text)
    except (TypeError, ValueError):
        return None
    lidar_t = (meta.get('lidar_to_sensor_transform')
               or (meta.get('lidar_intrinsics') or {}).get('lidar_to_sensor_transform'))
    imu_t = (meta.get('imu_to_sensor_transform')
             or (meta.get('imu_intrinsics') or {}).get('imu_to_sensor_transform'))
    if not (isinstance(lidar_t, list) and len(lidar_t) == 16 and isinstance(imu_t, list) and len(imu_t) == 16):
        return None
    lidar_frame = lidar_frame or ''
    if lidar_frame.endswith('os_sensor'):
        lidar = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    elif lidar_frame.endswith('os_lidar'):
        lidar = _quat_xyzw_xyz(lidar_t)
    else:
        return None
    if not (imu_frame or '').endswith('os_imu'):
        return None
    base = lidar_frame[:-len('os_lidar')] + 'os_sensor' if lidar_frame.endswith('os_lidar') else lidar_frame
    return {'lidar': lidar, 'imu': _quat_xyzw_xyz(imu_t), 'base': base}


def extrinsics_from_log(log_path: str | Path, lidar_topic: str, imu_topic: str) -> dict[str, Any] | None:
    """Return the extrinsics from a log's Ouster metadata, or None.

    The metadata is a String topic named ``*metadata``; the frames are those of the first LiDAR
    and IMU messages.
    """
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    from lidarslam.velodyne import register_types

    typestore = get_typestore(Stores.LATEST)
    register_types(typestore)
    with AnyReader([Path(log_path)], default_typestore=typestore) as reader:
        meta = [c for c in reader.connections if c.msgtype == STRING and c.topic.endswith('metadata')]
        if not meta:
            return None
        text = None
        for connection, _, raw in reader.messages(connections=meta[:1]):
            text = reader.deserialize(raw, connection.msgtype).data
            break
        frames = {}
        for topic in (lidar_topic, imu_topic):
            connections = [c for c in reader.connections if c.topic == topic]
            for connection, _, raw in reader.messages(connections=connections):
                frames[topic] = str(reader.deserialize(raw, connection.msgtype).header.frame_id)
                break
    if text is None:
        return None
    return extrinsics_from_metadata(text, frames.get(lidar_topic, ''), frames.get(imu_topic, ''))


def fill_parameters(params: dict[str, Any], log_path: str | Path) -> dict[str, Any] | None:
    """Set both extrinsics (and base_frame, if unset) from the log's Ouster metadata.

    Only when the parameters give neither extrinsic: extrinsics the parameters give always win.
    Returns what was filled in, or None.
    """
    if LIDAR_EXTRINSIC in params or IMU_EXTRINSIC in params:
        return None
    if not params.get('lidar_topic') or not params.get('imu_topic'):
        return None
    found = extrinsics_from_log(log_path, params['lidar_topic'], params['imu_topic'])
    if found is None:
        return None
    params[LIDAR_EXTRINSIC] = found['lidar']
    params[IMU_EXTRINSIC] = found['imu']
    params.setdefault('base_frame', found['base'])
    return found
