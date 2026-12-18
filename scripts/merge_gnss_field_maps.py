#!/usr/bin/env python3
"""Combine GNSS-aligned maps of the same site in the first session's local frame."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import struct
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from mid360_robot_loop_alignment_analyzer import _decompress_lzf
from verify_autoware_map import MapVerifier, parse_pcd_header

FIELDS = ['x', 'y', 'z', 'intensity']


def read_cloud(path):
    header = parse_pcd_header(str(path))
    count = header['points']
    if (header['fields'] != FIELDS or header['size'] != [4] * 4 or header['type'] != ['F'] * 4
            or header['count'] != [1] * 4 or not count):
        raise ValueError(f'{path}: expected a nonempty float32 XYZI cloud')
    with path.open('rb') as stream:
        stream.seek(header['header_bytes'])
        if header['data'] == 'binary_compressed':
            compressed, expanded = struct.unpack('<II', stream.read(8))
            if expanded != count * 16:
                raise ValueError(f'{path}: invalid expanded point cloud size')
            data = _decompress_lzf(stream.read(compressed), expanded)
            points = np.frombuffer(data, dtype='<f4').reshape(4, count).T.copy()
        elif header['data'] == 'binary':
            points = np.fromfile(stream, dtype='<f4').reshape(-1, 4)
        else:
            raise ValueError(f'{path}: expected a binary or binary-compressed cloud')
    if len(points) != count or not np.isfinite(points).all():
        raise ValueError(f'{path}: invalid point count or non-finite points')
    return points


def write_cloud(path, points):
    count = len(points)
    header = ('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
              f'COUNT 1 1 1 1\nWIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {count}\nDATA binary\n')
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        points.astype('<f4', copy=False).tofile(stream)


def local_scale(latitude):
    # Match core/include/graph_based_slam/gnss_geometry.hpp.
    eccentricity_squared = 1. - (1. - 1. / 298.257223563)**2
    latitude = np.deg2rad(latitude)
    curvature = 1. - eccentricity_squared * np.sin(latitude)**2
    prime_vertical = 6378137. / np.sqrt(curvature)
    return np.array([np.deg2rad(prime_vertical * np.cos(latitude)),
                     np.deg2rad(prime_vertical * (1. - eccentricity_squared) / curvature), 1.])


def read_origin(folder, altitude):
    summary = folder / 'run_summary.json'
    if summary.exists() and json.loads(summary.read_text(encoding='utf-8')).get('gnss_yaw_aligned') is False:
        raise ValueError(f'{folder}: the mapping run did not align to GNSS yaw')
    projector = yaml.safe_load((folder / 'map_projector_info.yaml').read_text(encoding='utf-8'))
    if projector['projector_type'] != 'LocalCartesian':
        raise ValueError(f'{folder}: expected a GNSS-anchored LocalCartesian map')
    origin = projector['map_origin']
    coordinates = np.array([origin['longitude'], origin['latitude'], float(altitude)])
    if not np.isfinite(coordinates).all() or abs(coordinates[0]) > 180 or abs(coordinates[1]) >= 90:
        raise ValueError(f'{folder}: invalid map origin')
    return coordinates, projector['vertical_datum']


def tile(folder, points, size):
    folder.mkdir()
    cells = np.floor(points[:, :2] / size).astype(np.int64)
    order = np.lexsort((cells[:, 1], cells[:, 0]))
    sorted_cells = cells[order]
    breaks = np.flatnonzero(np.any(np.diff(sorted_cells, axis=0), axis=1)) + 1
    metadata = {'x_resolution': float(size), 'y_resolution': float(size)}
    for indices in np.split(order, breaks):
        x, y = (cells[indices[0]] * size).tolist()
        name = f'{x}_{y}.pcd'
        metadata[name] = [x, y]
        write_cloud(folder / name, points[indices])
    (folder / 'pointcloud_map_metadata.yaml').write_text(
        yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
    return len(metadata) - 2


def low_surface(points):
    """Select low returns in locally flat 1 m cells for overlap height checks."""
    x, y = np.floor(points[:, :2]).astype(np.int64).T
    keys = (x << 32) | (y & 0xffffffff)
    order = np.lexsort((points[:, 2], keys))
    keys, first, count = np.unique(keys[order], return_index=True, return_counts=True)
    lower = points[order[first + (count - 1) // 5], 2]
    upper = points[order[first + (count - 1) * 3 // 4], 2]
    good = (count >= 8) & (upper - lower <= .45)
    return keys[good], lower[good]


def overlap_height(reference, candidate):
    """Estimate a bounded height offset and check it on held-out spatial blocks."""
    keys, ref_ids, ids = np.intersect1d(reference[0], candidate[0], assume_unique=True,
                                       return_indices=True)
    error = reference[1][ref_ids] - candidate[1][ids]
    x, y = keys >> 32, keys.astype(np.int32).astype(np.int64)
    block_x, block_y = x // 10, y // 10
    hold = (block_x + block_y) % 2 == 0
    blocks = (block_x << 32) | (block_y & 0xffffffff)
    report = {'shared_flat_cells': len(keys), 'height_correction_m': 0.}
    if min(np.count_nonzero(hold), np.count_nonzero(~hold)) < 80 or min(
            len(np.unique(blocks[hold])), len(np.unique(blocks[~hold]))) < 3:
        return {**report, 'status': 'insufficient_spatial_overlap'}
    estimate = float(np.median(error[~hold]))
    shift = float(np.clip(estimate, -.50, .50))
    before = np.quantile(np.abs(error[hold]), [.5, .9]).tolist()
    after = np.quantile(np.abs(error[hold] - shift), [.5, .9]).tolist()
    result = {**report, 'unbounded_estimate_m': estimate, 'candidate_m': shift,
              'held_out_abs_error_p50_p90_m_before': before,
              'held_out_abs_error_p50_p90_m_after_candidate': after}
    if before[0] - after[0] < .035 or after[1] > before[1] + .03:
        return {**result, 'status': 'held_out_improvement_not_established'}
    return {**result, 'status': 'applied', 'height_correction_m': shift}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', nargs=2, action='append', required=True,
                        metavar=('MAP_DIR', 'ORIGIN_ALTITUDE_M'),
                        help='Repeat per session, with the preferred map first')
    parser.add_argument('--out', type=Path, required=True, help='New output directory')
    parser.add_argument('--voxel-m', type=float, default=.20)
    parser.add_argument('--tile-m', type=int, default=20)
    parser.add_argument('--level-overlap', action='store_true',
                        help='Apply a small height correction only when validated on held-out overlap')
    args = parser.parse_args()
    if (len(args.session) < 2 or not 0 < args.voxel_m < float('inf')
            or args.tile_m <= 0 or args.out.exists()):
        parser.error('Provide two or more sessions, positive resolutions, and a new output path')

    sources = [(Path(folder).expanduser().resolve(), altitude) for folder, altitude in args.session]
    origins = [read_origin(folder, altitude) for folder, altitude in sources]
    anchor, datum = origins[0]
    scale = local_scale(anchor[1])
    clouds, transforms = [], []
    reference = None
    for (folder, _), (origin, vertical_datum) in zip(sources, origins):
        if vertical_datum != datum:
            raise ValueError(f'{folder}: vertical datum differs from the first session')
        points = read_cloud(folder / 'map.pcd')
        ratio = scale / local_scale(origin[1])
        offset = (origin - anchor) * scale
        points[:, :3] = points[:, :3] * ratio + offset
        transform = {'source': str(folder), 'origin_lon_lat_alt_m': origin.tolist(),
                     'xyz_scale': ratio.tolist(), 'xyz_offset_m': offset.tolist()}
        if args.level_overlap:
            surface = low_surface(points)
            if reference is None:
                reference = surface
            else:
                check = overlap_height(reference, surface)
                shift = check['height_correction_m']
                points[:, 2] += shift
                transform['overlap_height'] = check
                transform['xyz_offset_m'][2] += shift
                spare = ~np.isin(surface[0], reference[0], assume_unique=True)
                reference = (np.concatenate((reference[0], surface[0][spare])),
                             np.concatenate((reference[1], surface[1][spare] + shift)))
        clouds.append(points)
        transforms.append(transform)
    points = np.concatenate(clouds)
    source_count = len(points)
    voxels = np.floor(points[:, :3].astype(np.float64) / args.voxel_m).astype(np.int64)
    _, keep = np.unique(voxels, axis=0, return_index=True)
    points = points[np.sort(keep)]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.field-map-', dir=args.out.parent) as tmp:
        staging = Path(tmp) / 'map'
        staging.mkdir()
        write_cloud(staging / 'map.pcd', points)
        tiles = tile(staging / 'pointcloud_map', points, args.tile_m)
        for index, ((folder, _), transform) in enumerate(zip(sources, transforms), start=1):
            trajectory = folder / 'trajectory_optimized.tum'
            if not trajectory.is_file():
                continue
            poses = np.loadtxt(trajectory, ndmin=2)
            if poses.shape[1] != 8 or not np.isfinite(poses).all():
                raise ValueError(f'{trajectory}: expected a finite TUM trajectory')
            poses[:, 1:4] = poses[:, 1:4] * transform['xyz_scale'] + transform['xyz_offset_m']
            name = f'session_{index:02d}_trajectory.tum'
            np.savetxt(staging / name, poses, fmt='%.9f')
            transform['trajectory'] = name
        shutil.copyfile(sources[0][0] / 'map_projector_info.yaml', staging / 'map_projector_info.yaml')
        if not MapVerifier(staging / 'pointcloud_map').run():
            raise RuntimeError('Generated tiles failed validation')
        receipt = {'method': 'GNSS local frame conversion and voxel selection in input order',
                   'origin_lon_lat_alt_m': anchor.tolist(), 'sessions': transforms,
                   'voxel_m': args.voxel_m, 'source_points': source_count,
                   'points': len(points), 'tiles': tiles}
        (staging / 'merge_report.json').write_text(json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
        staging.rename(args.out)


if __name__ == '__main__':
    main()
