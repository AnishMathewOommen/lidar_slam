#!/usr/bin/env python3
"""Write docs/demo/velodyne_calibrations.json: the browser's Velodyne calibrations.

For each model lidarslam.velodyne knows (VLP16, 32C, 32E, VLS128) the calibration YAML of
lidarslam_core/third_party/velodyne_pointcloud/params with every scalar kept as written (as
lidarslam.velodyne.load_calibration reads it: the decoder converts the text as yaml-cpp does),
as {"scalars": {...}, "lasers": [{...}]}, which web/velodyne_web.cpp velodyne_create takes.

  python3 web/make_velodyne_calibrations.py [--check]
"""

import argparse
import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / 'lidarslam_core' / 'third_party' / 'velodyne_pointcloud' / 'params'
OUT = ROOT / 'docs' / 'demo' / 'velodyne_calibrations.json'
# lidarslam_core/python/lidarslam/velodyne.py MODEL_CALIBRATIONS.
MODELS = {'VLP16': 'VLP16db.yaml', '32C': 'VeloView-VLP-32C.yaml', '32E': '32db.yaml', 'VLS128': 'VLS128.yaml'}


def calibration(path: Path) -> dict:
    document = yaml.load(path.read_text(encoding='utf-8'), Loader=yaml.BaseLoader)  # noqa: S506
    return {
        'file': path.name,
        'scalars': {k: v for k, v in document.items() if isinstance(v, str)},
        'lasers': document['lasers'],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true', help='exit 1 if the committed file differs')
    args = parser.parse_args()
    text = json.dumps({model: calibration(PARAMS / name) for model, name in MODELS.items()},
                      indent=None, separators=(',', ':'), sort_keys=True) + '\n'
    if args.check:
        if OUT.read_text(encoding='utf-8') != text:
            print(f'{OUT} is out of date: run python3 web/make_velodyne_calibrations.py', file=sys.stderr)
            return 1
        print(f'{OUT.name} up to date')
        return 0
    OUT.write_text(text, encoding='utf-8')
    print(f'wrote {OUT} ({len(text)} bytes)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
