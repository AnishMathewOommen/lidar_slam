#!/usr/bin/env python3
"""Export intensity-bearing map points from the raw sweeps at optimized submap poses."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import yaml

from lidarslam.params import load_parameters
from merge_gnss_field_maps import tile, write_cloud
from run_field_map import FieldLog, NSEC, POINT_TIME_TYPES, stamp_ns
from verify_autoware_map import MapVerifier


def trajectory(path):
    poses = np.loadtxt(path, ndmin=2)
    if (poses.shape[1] != 8 or len(poses) < 2 or not np.isfinite(poses).all()
            or np.any(np.diff(poses[:, 0]) <= 0)):
        raise ValueError(f'{path}: expected a time-ordered TUM trajectory')
    return poses


def scan_fields(cloud):
    fields = {field.name: field for field in cloud.fields}
    time = fields['time']
    signal = fields.get('intensity', fields.get('reflectivity'))
    signal_types = {2: 'u1', 4: '<u2', 6: '<u4', **POINT_TIME_TYPES}
    if signal is None or signal.datatype not in signal_types:
        raise ValueError('Expected a numeric intensity or reflectivity field in the LiDAR data')
    data = cloud.data

    def values(field, dtype):
        return np.ndarray((cloud.width,), dtype=dtype, buffer=data,
                          offset=field.offset, strides=(cloud.point_step,))

    xyz = np.column_stack([values(fields[axis], '<f4') for axis in 'xyz'])
    return xyz, values(time, POINT_TIME_TYPES[time.datatype]), values(signal, signal_types[signal.datatype])


def representatives(points, leaf):
    """Keep the measured return closest to each voxel center, including its original intensity."""
    xyz = points[:, :3].astype(np.float64)
    voxels = np.floor(xyz / leaf).astype(np.int32)
    delta = xyz - (voxels + .5) * leaf
    order = np.lexsort((np.einsum('ij,ij->i', delta, delta), *voxels.T[::-1]))
    first = np.r_[True, np.any(np.diff(voxels[order], axis=0), axis=1)]
    return points[order[first]]


def isolated_points(points, radius, neighbors):
    """Require measured spatial support without smoothing or moving retained points."""
    if radius == 0. or neighbors == 0:
        return points
    xyz = points[:, :3]
    tree = cKDTree(xyz)
    supported = np.empty(len(points), dtype=bool)
    for start in range(0, len(points), 250_000):
        stop = min(start + 250_000, len(points))
        distance, _ = tree.query(xyz[start:stop], k=[neighbors + 1],
                                 distance_upper_bound=radius, workers=4)
        supported[start:stop] = np.isfinite(distance[:, 0])
    return points[supported]


def sweep_to_map(xyz, offsets, intensity, scan_start, keyframe, odom, rotations, extrinsic,
                 max_odometry_gap=.40):
    """Use continuous odometry for intra-sweep motion and the optimized pose for placement."""
    last = keyframe[0]
    # Quantize time only for interpolation, to reuse transforms across points within 1 ms.
    bins, inverse = np.unique(np.rint(offsets * 1000).astype(np.int32), return_inverse=True)
    sample_times = scan_start + bins / 1000.
    times = np.clip(np.r_[sample_times, last], odom[0, 0], odom[-1, 0])
    # Never interpolate through a longer odometry dropout.
    intervals = np.clip(np.searchsorted(odom[:, 0], times, side='right'), 1, len(odom) - 1)
    left = odom[intervals - 1, 0]
    right = odom[intervals, 0]
    needs_interpolation = np.minimum(times - left, right - times) > .001
    covered = np.abs(times - np.r_[sample_times, last]) <= .002
    if np.any(needs_interpolation & (right - left > max_odometry_gap)) or not covered.all():
        return None
    position = np.column_stack([np.interp(times, odom[:, 0], axis) for axis in odom[:, 1:4].T])
    rotation = rotations(times)
    local = rotation[:-1] * extrinsic[0]
    correction = Rotation.from_quat(keyframe[4:]) * rotation[-1].inv()
    linear = (correction * local).as_matrix()
    location = keyframe[1:4] + correction.apply(
        position[:-1] - position[-1] + rotation[:-1].apply(extrinsic[1]))
    result = np.empty((len(xyz), 4), dtype='<f4')
    result[:, :3] = np.einsum('nij,nj->ni', linear[inverse], xyz) + location[inverse]
    result[:, 3] = intensity
    return result


def export_points(profile, source, leaf, max_range, max_odometry_gap):
    config = yaml.safe_load(profile.read_text(encoding='utf-8'))
    params = load_parameters(profile.parent / Path(config['odometry_params']).expanduser())
    lidar_topic, imu_topic = params['lidar_topic'], params['imu_topic']
    # Only the LiDAR recording is required during export.
    config['sources'] = [
        {'bags': entry['bags'], 'topics': [lidar_topic]}
        for entry in config['sources'] if lidar_topic in entry['topics']
    ]
    replay = FieldLog(config, profile.parent, lidar_topic, imu_topic, None, None)
    poses = trajectory(source / 'trajectory_optimized.tum')
    odom = trajectory(source / 'odometry_tum.txt')
    rotations = Slerp(odom[:, 0], Rotation.from_quat(odom[:, 4:]))
    mount = np.array(params['extrinsic_lidar2base_quat_xyzw_xyz'])
    extrinsic = Rotation.from_quat(mount[:4]), mount[4:]
    seen = np.zeros(len(poses), dtype=bool)
    chunks, batch = [], []
    batched = skipped = 0
    with replay.open(profile) as log:
        for record in log.records([lidar_topic]):
            cloud = record.message
            # FieldLog records the sweep end before masking individual returns.
            end = replay.last[lidar_topic] / NSEC
            right = np.clip(np.searchsorted(poses[:, 0], end), 1, len(poses) - 1)
            index = min((right - 1, right), key=lambda i: abs(poses[i, 0] - end))
            if seen[index] or abs(poses[index, 0] - end) > .003:
                continue
            seen[index] = True
            xyz, offsets, intensity = scan_fields(cloud)
            range_squared = np.einsum('ij,ij->i', xyz, xyz)
            valid = (np.isfinite(intensity) & (range_squared <= max_range**2)
                     & (range_squared >= float(params.get('min_range', 1.))**2))
            if not valid.any():
                skipped += 1
                continue
            points = sweep_to_map(xyz[valid], offsets[valid], intensity[valid],
                                  stamp_ns(cloud) / NSEC, poses[index], odom, rotations, extrinsic,
                                  max_odometry_gap)
            if points is None:
                skipped += 1
                continue
            batch.append(points)
            batched += len(points)
            if batched >= 750_000:
                chunks.append(representatives(np.concatenate(batch), leaf))
                batch, batched = [], 0
            if seen.all():
                break
    if batch:
        chunks.append(representatives(np.concatenate(batch), leaf))
    if not chunks:
        raise ValueError('No LiDAR sweeps could be paired with optimized poses')
    result = representatives(np.concatenate(chunks), leaf)
    return result, {'optimized_poses': len(poses), 'matched_sweeps': int(seen.sum()),
                    'matched_sweeps_without_usable_motion': skipped,
                    'scans_read': replay.counts[lidar_topic]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', type=Path, help='Field replay YAML used to build the pose graph')
    parser.add_argument('--source', type=Path, required=True, help='Completed field mapping output')
    parser.add_argument('--out', type=Path, required=True, help='New output directory')
    parser.add_argument('--voxel-m', type=float, default=.10)
    parser.add_argument('--max-range-m', type=float, default=70.)
    parser.add_argument('--support-radius-m', type=float, default=.60)
    parser.add_argument('--min-neighbors', type=int, default=2)
    parser.add_argument('--min-sweep-coverage', type=float, default=.95)
    parser.add_argument('--max-odometry-gap-seconds', type=float, default=.40)
    parser.add_argument('--tile-m', type=int, default=20)
    args = parser.parse_args()
    if (not np.isfinite([args.voxel_m, args.max_range_m, args.support_radius_m,
                         args.max_odometry_gap_seconds]).all()
            or min(args.voxel_m, args.max_range_m, args.tile_m, args.max_odometry_gap_seconds) <= 0
            or min(args.support_radius_m, args.min_neighbors) < 0
            or not 0 < args.min_sweep_coverage <= 1 or args.out.exists()):
        parser.error('Provide valid filter sizes and a new output directory')
    points, receipt = export_points(args.profile.resolve(), args.source, args.voxel_m, args.max_range_m,
                                   args.max_odometry_gap_seconds)
    usable = receipt['matched_sweeps'] - receipt['matched_sweeps_without_usable_motion']
    coverage = usable / receipt['optimized_poses']
    if coverage < args.min_sweep_coverage:
        raise ValueError(f'Usable sweep coverage is {coverage:.1%}; check the replay profile and timestamps')
    count = len(points)
    points = isolated_points(points, args.support_radius_m, args.min_neighbors)
    if not len(points):
        raise ValueError('The spatial support filter removed every point')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.field-export-', dir=args.out.parent) as temporary:
        staging = Path(temporary) / 'map'
        staging.mkdir()
        write_cloud(staging / 'map.pcd', points)
        tiles = tile(staging / 'pointcloud_map', points, args.tile_m)
        for name in ('map_projector_info.yaml', 'trajectory_optimized.tum', 'run_summary.json'):
            path = args.source / name
            if path.exists():
                shutil.copyfile(path, staging / name)
        if not MapVerifier(staging / 'pointcloud_map').run():
            raise RuntimeError('Generated tiles failed validation')
        receipt.update({'source': str(args.source), 'voxel_m': args.voxel_m,
                        'max_range_m': args.max_range_m, 'support_radius_m': args.support_radius_m,
                        'usable_sweep_fraction': coverage,
                        'max_odometry_gap_seconds': args.max_odometry_gap_seconds,
                        'min_neighbors': args.min_neighbors, 'points_before_support_filter': count,
                        'points': len(points), 'tiles': tiles,
                        'nonzero_intensity_fraction': float(np.count_nonzero(points[:, 3]) / len(points))})
        (staging / 'export_report.json').write_text(json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
        staging.rename(args.out)


if __name__ == '__main__':
    main()
