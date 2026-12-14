#!/usr/bin/env python3
"""Check the browser demo's map files (written by web/map_export_check.mjs) with other readers.

PCD and PLY bodies must equal the finite input points; LAS (read with laspy) must be within half
its 1 mm quantum; the voxel-filtered PCD must be smaller; the TUM file must have the two poses.
The Autoware map zip must unpack to graph_based_slam's layout, with the metadata and per-tile
point counts the C++ tiling gives (web/autoware_tiles_check.cpp, built with --tiles), and pass
scripts/verify_autoware_map.py --check-bounds (every point inside its tile).

  python3 web/map_export_verify.py DIR [--tiles PATH_TO_autoware_tiles_check]
"""

import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

import laspy
import numpy as np


def body(path: Path, marker: bytes) -> tuple[str, np.ndarray]:
    blob = path.read_bytes()
    end = blob.index(marker) + len(marker)
    return blob[:end].decode(), np.frombuffer(blob[end:], '<f4').reshape(-1, 3)


def main() -> int:
    d = Path(sys.argv[1])
    points = np.fromfile(d / 'points.f32', '<f4').reshape(-1, 3)
    points = points[np.isfinite(points).all(1)]
    header, pcd = body(d / 'map.pcd', b'DATA binary\n')
    assert f'POINTS {len(points)}' in header and np.array_equal(pcd, points), 'PCD'
    _, ply = body(d / 'map.ply', b'end_header\n')
    assert np.array_equal(ply, points), 'PLY'
    las = laspy.read(d / 'map.las')
    assert las.header.version.major == 1 and las.header.version.minor == 2, 'LAS version'
    xyz = np.stack([las.x, las.y, las.z], 1)
    assert len(xyz) == len(points) and np.abs(xyz - points).max() <= 0.0005 + 1e-9, 'LAS'
    _, voxel = body(d / 'map_voxel.pcd', b'DATA binary\n')
    assert 0 < len(voxel) < len(points), 'voxel filter'
    tum = np.loadtxt(d / 'trajectory.tum')
    assert tum.shape == (2, 8) and tum[1, 0] == 2.5, 'TUM'
    print(f'map files OK: {len(points)} points, {len(voxel)} after the voxel filter')
    if '--tiles' in sys.argv:
        check_autoware(d, Path(sys.argv[sys.argv.index('--tiles') + 1]))
    return 0


def check_autoware(d: Path, tiles: Path) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        zipfile.ZipFile(d / 'autoware_map.zip').extractall(tmp)
        root = Path(tmp) / 'lidarslam_autoware_map'
        cpp = subprocess.run([str(tiles), str(d / 'around.f32')], capture_output=True, text=True, check=True)
        metadata = (root / 'pointcloud_map' / 'pointcloud_map_metadata.yaml').read_text()
        assert metadata == cpp.stdout, 'Autoware metadata differs from graph_based_slam'
        for line in cpp.stderr.split('\n'):
            if not line:
                continue
            name, count = line.split()
            _, cell = body(root / 'pointcloud_map' / name, b'DATA binary\n')
            assert len(cell) == int(count), f'{name}: {len(cell)} points, C++ has {count}'
        assert (root / 'map_projector_info.yaml').read_text() == 'projector_type: Local\n'
        whole = body(root / 'map.pcd', b'DATA binary\n')[1]
        cells = sum(int(line.split()[1]) for line in cpp.stderr.split('\n') if line)
        assert len(whole) == cells, 'map.pcd'
        repo = Path(__file__).resolve().parents[1]
        subprocess.run([sys.executable, str(repo / 'scripts' / 'verify_autoware_map.py'), '--check-bounds',
                        str(root / 'pointcloud_map')], check=True, stdout=subprocess.DEVNULL)
        print(f'Autoware map OK: {cells} points in {len(cpp.stderr.split()) // 2} tiles, as graph_based_slam tiles them')


if __name__ == '__main__':
    raise SystemExit(main())
