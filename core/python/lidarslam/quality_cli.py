"""python -m lidarslam check-mesh | check-bim: the command line of the model checks.

Each writes its report as JSON (``--out``) and Markdown (``--markdown``; also printed), and with
``--profile`` holds it to a gate: the profile's rules (dotted keys into the report, each with
``exact``, ``min`` or ``max``, as scripts/evaluate_bim_regression_gate.py reads them), the exit
status 1 when one is broken.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

from lidarslam import quality_common as qc


def _floats(text: str) -> list[float]:
    try:
        return qc.parse_taus(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def _common(p: argparse.ArgumentParser, model: str) -> None:
    p.add_argument('--points', metavar='CLOUD',
                   help='the map the model was made from: PCD (or a directory of PCD tiles), '
                        'PLY, XYZ/TXT/CSV or NPY')
    p.add_argument('--reference', metavar='FILE',
                   help=f'a reference to measure the {model} against, in the same frame')
    p.add_argument('--points-transform', metavar='FILE',
                   help='4 x 4 transform (16 numbers row by row, or JSON {"T": ...}) taking the '
                        "points into the model's frame")
    p.add_argument('--reference-transform', metavar='FILE',
                   help="4 x 4 transform taking the reference into the model's frame")
    p.add_argument('--voxel', type=float, default=0.0,
                   help='thin the points to one per cube of this size first (m; default 0: all)')
    p.add_argument('--out', metavar='JSON', help='where to write the report as JSON')
    p.add_argument('--markdown', metavar='MD', help='where to write the report as Markdown')
    p.add_argument('--profile', metavar='JSON',
                   help='a gate profile: exit 1 when the report breaks one of its rules')
    p.add_argument('--case', help='the profile case to hold the report to (when it has several)')
    p.add_argument('--quiet', action='store_true', help='print nothing')


def add_parsers(sub: Any) -> None:
    from lidarslam import bim_check, mesh_check

    mesh = sub.add_parser(
        'check-mesh', help='check a surface mesh: on its own, against the map, against a reference')
    mesh.add_argument('mesh', help='the mesh (PLY or OBJ)')
    _common(mesh, 'mesh (a mesh, PLY or OBJ, or a point cloud)')
    d = mesh_check.DEFAULTS
    mesh.add_argument('--taus', type=_floats, default=list(d['taus']),
                      help='thresholds for precision, recall and F-score (m, comma separated; '
                           'default 0.02,0.05,0.10)')
    mesh.add_argument('--support', type=float, default=d['support'],
                      help='surface farther than this from every point is unsupported (m; default '
                           f"{d['support']})")
    mesh.add_argument('--spacing', type=float, default=d['spacing'],
                      help=f"points spread over the surface this far apart (m; default {d['spacing']})")

    bim = sub.add_parser(
        'check-bim', help='check a building model (IFC): on its own, against the map, against a '
                          'reference model')
    bim.add_argument('ifc', help='the model (IFC2X3 or IFC4, STEP)')
    _common(bim, 'model (another IFC)')
    d = bim_check.DEFAULTS
    bim.add_argument('--tolerance', type=float, default=d['tolerance'],
                     help=f"a point this near its element is as modelled (m; default {d['tolerance']})")
    bim.add_argument('--reach', type=float, default=d['reach'],
                     help='a point farther than this from every element is not explained (m; '
                          f"default {d['reach']})")
    bim.add_argument('--support', type=float, default=d['support'],
                     help=f"a surface with a point this near is supported (m; default {d['support']})")
    bim.add_argument('--presence', type=float, default=d['presence'],
                     help='a surface with a point this near is there, if misplaced; an element with too '
                          f"little of it was made up (m; default {d['presence']})")
    bim.add_argument('--clash', type=float, default=d['clash'],
                     help='elements sharing this share of the smaller one\'s volume clash (default '
                          f"{d['clash']})")
    bim.add_argument('--taus', type=_floats, default=list(d['taus']),
                     help='thresholds for the surfaces against the reference (m; default '
                          '0.05,0.10,0.20)')
    bim.add_argument('--wall-taus', type=_floats, default=list(d['wall_taus']),
                     help='thresholds for the wall axes against the reference (m; default 0.10,0.20)')


def main_args(args: Any) -> int:
    from lidarslam import bim_check, mesh_check

    points_t = qc.read_transform(args.points_transform)
    reference_t = qc.read_transform(args.reference_transform)
    if args.command == 'check-mesh':
        module = mesh_check
        report = mesh_check.check(args.mesh, points_path=args.points,
                                  reference_path=args.reference, points_transform=points_t,
                                  reference_transform=reference_t, taus=args.taus,
                                  support=args.support, spacing=args.spacing, voxel=args.voxel)
    else:
        module = bim_check
        report = bim_check.check(args.ifc, points_path=args.points, reference_path=args.reference,
                                 points_transform=points_t, reference_transform=reference_t,
                                 tolerance=args.tolerance, reach=args.reach, support=args.support,
                                 presence=args.presence,
                                 clash=args.clash, taus=args.taus, wall_taus=args.wall_taus,
                                 voxel=args.voxel)
    if args.profile:
        report['gate'] = qc.gate(report, args.profile, args.case)
    text = module.markdown(report)
    if args.out:
        qc.write_json(report, args.out)
    if args.markdown:
        Path(args.markdown).write_text(text, encoding='utf-8')
    if not args.quiet:
        print(text)
    return 0 if not report.get('gate') or report['gate']['passed'] else 1
