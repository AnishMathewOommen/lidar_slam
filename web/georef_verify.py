#!/usr/bin/env python3
"""Check the browser's georeferenced Autoware map (written by web/georef_check.mjs).

- map_projector_info.yaml must equal graph_based_slam's (map_saver.hpp projectorInfoYaml, printed by
  web/autoware_tiles_check.cpp --projector) for the same origin;
- lanelet2_map.osm must pass scripts/simple_lanelet2_generator.py's structural validation (ele tags,
  Autoware lanelet tags, left/right ways, adjacent lanelets sharing boundary nodes), and every
  node's lat/lon must be its local_x/local_y converted by that script's local_to_wgs84;
- the zip must hold pointcloud_map/, its metadata, map.pcd, map_projector_info.yaml and the OSM,
  and pass scripts/verify_autoware_map.py --check-bounds.

  python3 web/georef_verify.py DIR --tiles PATH_TO_autoware_tiles_check
"""

import argparse
import importlib.util
import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import numpy as np


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('dir', type=Path)
    parser.add_argument('--tiles', required=True, help='web/autoware_tiles_check.cpp, built')
    args = parser.parse_args()
    info = json.loads((args.dir / 'georef.json').read_text())
    spec = importlib.util.spec_from_file_location(
        'simple_lanelet2_generator', Path(__file__).resolve().parents[1] / 'scripts' / 'simple_lanelet2_generator.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)

    with zipfile.ZipFile(args.dir / 'autoware_map_gnss.zip') as z:
        names = set(z.namelist())
        root = 'lidarslam_autoware_map/'
        for required in ('map_projector_info.yaml', 'map.pcd', 'lanelet2_map.osm',
                         'pointcloud_map/pointcloud_map_metadata.yaml'):
            assert root + required in names, f'missing {required}'
        projector = z.read(root + 'map_projector_info.yaml').decode()
        osm_text = z.read(root + 'lanelet2_map.osm').decode()
        with tempfile.TemporaryDirectory() as tmp:
            z.extractall(tmp)
            verifier = Path(__file__).resolve().parents[1] / 'scripts' / 'verify_autoware_map.py'
            subprocess.run([sys.executable, str(verifier), '--check-bounds', str(Path(tmp) / 'lidarslam_autoware_map')],
                           check=True)
    expected = subprocess.run([args.tiles, '--projector', info['latitude'], info['longitude']],
                              check=True, capture_output=True, text=True).stdout
    assert projector == expected, f'map_projector_info.yaml:\n{projector}\nC++:\n{expected}'
    assert osm_text == (args.dir / 'lanelet2_map.osm').read_text(), 'OSM in the zip'

    osm = ET.fromstring(osm_text)
    ok, messages = generator.validate_structure(osm)
    print('\n'.join(messages))
    assert ok, 'lanelet2 structure'
    nodes = osm.findall('node')
    tags = [{t.get('k'): float(t.get('v')) for t in n.findall('tag')} for n in nodes]
    local = np.array([[t['local_x'], t['local_y'], t['ele']] for t in tags])
    lat, lon, _ = generator.local_to_wgs84(local[:, 0], local[:, 1], local[:, 2],
                                           float(info['latitude']), float(info['longitude']))
    got = np.array([[float(n.get('lat')), float(n.get('lon'))] for n in nodes])
    # local_x/local_y are written to 0.1 mm: about 1e-9 degrees.
    err = np.abs(got - np.stack([lat, lon], 1)).max()
    assert err < 5e-9, f'lat/lon differ from local_x/local_y by {err} deg'
    print(f'georef map OK: {len(nodes)} nodes, {info["lanelets"]} lanelets, projector equals C++')
    return 0


if __name__ == '__main__':
    sys.exit(main())
