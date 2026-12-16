"""python -m lidarslam: sensor logs and odometry without ROS 2.

  inspect <log>                         list topics, message types and counts
  odometry <log> --params P --out DIR   RKO-LIO odometry with a ROS 2 parameter file
  backend <log> --params P --out DIR    graph_based_slam offline backend on a backend input
  map <log> --odometry-params P --backend-params P --out DIR
                                        odometry and backend in one pass over a sensor log
  join --params P -p session_bag_paths:=[...] -p session_backend_dirs:=[...] -p output_dir:=DIR
                                        multi-session join (graph_slam_multisession_join)
  live <log> --odometry-params P --backend-params P --out DIR [--realtime] [--speed S]
       [--store STORE]                  live mapping: the log played message by message, live
                                        (causal) poses as they come (lidarslam.live); with
                                        --store the session is added to a long-term map store
  store info|export|rollback|candidates|edit|apply-edit|rollback-edit|review-pack|assess STORE
                                        a long-term map store (lidarslam.store): list its
                                        sessions, export its Autoware bundle, take the latest
                                        session off the map; assess: should a session update
                                        the map, and where (lidarslam.update_assessment)
  colmap <log> --run DIR --image-topic T --out OUT
                                        a COLMAP scene for 3D Gaussian Splatting: the log's
                                        camera posed by a lidar_slam run, its map as the
                                        initial points, --depth-lidar-topic for a LiDAR
                                        depth per image (lidarslam.gsplat_export; needs
                                        pip install "lidarslam[gsplat]")
  share-report OUT_DIR [--lang en|ja] [--html F] [--pdf F]
                                        report.html and report.pdf of a map run to share, as the
                                        browser app's (lidarslam.share_report; the images and the
                                        PDF need Pillow: pip install "lidarslam[gsplat]")
  check-mesh MESH [--points CLOUD] [--reference REF] [--out JSON] [--markdown MD] [--profile P]
                                        a surface mesh checked: on its own (holes, non-manifold
                                        edges, pieces...), against the map's points (accuracy,
                                        completeness, F-score, surface no point supports) and
                                        against a reference (lidarslam.mesh_check)
  check-bim IFC [--points CLOUD] [--reference IFC] [--out JSON] [--markdown MD] [--profile P]
                                        a building model checked: on its own (GlobalIds, storeys,
                                        openings, clashes, spaces), against the map's points
                                        (distances, each element's coverage) and against a
                                        reference model (the ISPRS benchmark's wall measures;
                                        lidarslam.bim_check)
  mcp STORE [--propose-only] [--author agent:NAME]
                                        an MCP server (stdio) for an agent to review the
                                        store's changes (lidarslam.mcp_server; needs
                                        pip install "lidarslam[agent]")
"""

from __future__ import annotations

import argparse
import json
import sys

from lidarslam.io import SUPPORTED_TYPES, SensorLog


def _store_review(map_store, args) -> int:
    """store candidates | edit | apply-edit | rollback-edit (lidarslam.map_edits)."""
    from lidarslam import map_edits
    if args.action == 'review-pack':
        if not args.out:
            raise SystemExit('review-pack needs --out FILE')
        header = map_edits.review_pack(map_store, args.out, args.min_voxels)
        print(json.dumps({'out': args.out, 'candidates': len(header['candidates']),
                          'sessions': header['sessions'], 'edits': header['edits']}, indent=2))
    elif args.action == 'candidates':
        items = map_edits.candidates(map_store, args.min_voxels)
        print(json.dumps([{k: v for k, v in c.items() if k != 'voxel_keys'} for c in items],
                         indent=2))
    elif args.action == 'rollback-edit':
        print(json.dumps(map_store.rollback_edit(), indent=2))
    else:
        if args.action == 'apply-edit':
            if not args.file:
                raise SystemExit('apply-edit needs --file')
            edit = map_edits.read(args.file)
        else:
            if not (args.author and args.reason):
                raise SystemExit('edit needs --author and --reason')
            boxes = lambda values: [(v[:3], v[3:]) for v in values]  # noqa: E731
            operations = map_edits.resolve(
                map_store, remove=args.remove, keep=args.keep,
                remove_boxes=boxes(args.remove_box), keep_boxes=boxes(args.keep_box),
                min_voxels=args.min_voxels)
            if not operations:
                raise SystemExit('nothing to edit: no candidate or box with stored points')
            edit = map_edits.make_edit(args.author, args.reason, operations)
        print(json.dumps(map_store.add_edit(edit, force=getattr(args, 'force', False)),
                         indent=2))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog='lidarslam')
    sub = parser.add_subparsers(dest='command', required=True)
    inspect = sub.add_parser('inspect', help='list topics, message types and counts of a log')
    inspect.add_argument('log', help='rosbag2 directory or ROS 1 .bag file')
    odometry = sub.add_parser('odometry', help='RKO-LIO odometry on a log (no ROS 2)')
    odometry.add_argument('log', help='rosbag2 directory or ROS 1 .bag file')
    odometry.add_argument('--params', required=True,
                          help='RKO-LIO parameter file (ROS 2 ros__parameters layout or flat YAML)')
    odometry.add_argument('--out', required=True, help='output directory')
    odometry.add_argument('--lidar-topic', help='overrides lidar_topic')
    odometry.add_argument('--imu-topic', help='overrides imu_topic')
    odometry.add_argument('--run-name', default='odometry', help='output file stem')
    backend = sub.add_parser(
        'backend', help='graph_based_slam offline backend on a recorded backend input (no ROS 2)')
    backend.add_argument('log', help='backend-input log (odometry + deskewed clouds)')
    backend.add_argument('--params', required=True, action='append',
                         help='graph_based_slam parameter file; repeat to layer files')
    backend.add_argument('--out', required=True, help='output directory (output_dir)')
    backend.add_argument('-p', '--param', action='append', default=[], metavar='NAME:=VALUE',
                         help='parameter override, as ROS 2 -p (YAML value)')
    mapping = sub.add_parser(
        'map', help='odometry, then the backend on its deskewed scans, in one pass (no ROS 2)')
    mapping.add_argument('log', help='rosbag2 directory or ROS 1 .bag file (LiDAR + IMU)')
    mapping.add_argument('--odometry-params', required=True,
                         help='RKO-LIO parameter file (ROS 2 ros__parameters layout or flat YAML)')
    mapping.add_argument('--backend-params', required=True, action='append',
                         help='graph_based_slam parameter file; repeat to layer files')
    mapping.add_argument('--out', required=True, help='output directory')
    mapping.add_argument('--lidar-topic', help='overrides lidar_topic')
    mapping.add_argument('--imu-topic', help='overrides imu_topic')
    mapping.add_argument('-p', '--param', action='append', default=[], metavar='NAME:=VALUE',
                         help='backend parameter override, as ROS 2 -p (YAML value)')
    mapping.add_argument('--backend-input', metavar='DIR',
                         help='also record the backend input (rosbag2, MCAP) for later replays')
    live = sub.add_parser(
        'live', help='live mapping: play a log into a live session, poses as they come (no ROS 2)')
    live.add_argument('log', help='rosbag2 directory or ROS 1 .bag file (LiDAR + IMU)')
    live.add_argument('--odometry-params', required=True,
                      help='RKO-LIO parameter file (ROS 2 ros__parameters layout or flat YAML)')
    live.add_argument('--backend-params', required=True, action='append',
                      help='graph_based_slam parameter file; repeat to layer files')
    live.add_argument('--out', required=True, help='output directory')
    live.add_argument('-p', '--param', action='append', default=[], metavar='NAME:=VALUE',
                      help='backend parameter override, as ROS 2 -p (YAML value)')
    live.add_argument('--realtime', action='store_true',
                      help='hand each message over at its log time (sensor rate)')
    live.add_argument('--speed', type=float, default=1.0,
                      help='with --realtime: playback speed (2 = twice the sensor rate)')
    live.add_argument('--store', metavar='STORE',
                      help='add the session to this long-term map store (created when missing)')
    live.add_argument('--map-server', metavar='URL',
                      help='with --store: a map server (lidarslam serve); the store is a local '
                           'mirror, pulled before the session and the session pushed after')
    startup = live.add_mutually_exclusive_group()
    startup.add_argument('--initial-pose', nargs=7, type=float,
                         metavar=('X', 'Y', 'Z', 'QX', 'QY', 'QZ', 'QW'),
                         help='startup odometry frame in the store frame, as a pose')
    startup.add_argument('--start-near-first-submap', action='store_true',
                         help='search a launch area within 5 m of the first stored submap')
    startup.add_argument('--relocalize-anywhere', action='store_true',
                         help='search the whole store for the session start, for as long as the '
                              'session runs (experimental)')
    live.add_argument('--track-store', action='store_true',
                      help='after startup, try experimental loop factors against the stored map')
    live.add_argument('--track-shared-surfaces', action='store_true',
                      help='track against shared surfaces in two or more stored sessions')
    live.add_argument('--detect-changes', action='store_true',
                      help='trace anchored keyframe scans and remove stale voxels from store exports')
    live.add_argument('--filter-new-points', action='store_true',
                      help='detect changes and filter new points without repeated scan support')
    live.add_argument('--max-height-drift', type=float, default=1.5, metavar='M',
                      help='do not add an anchored session whose submaps differ in height from '
                           'the stored sessions by more than M m (95th percentile where the '
                           'paths overlap; 0 turns the check off)')
    live.add_argument('--no-tilt-correction', dest='correct_tilt', action='store_false',
                      help='add an anchored session at its anchor transform, without fitting its '
                           'roll, pitch and height to the stored sessions where the paths overlap')
    live.add_argument('--no-height-profile', dest='height_profile', action='store_false',
                      help='do not lower the submaps of an anchored session by a height offset '
                           'fitted along the session to the stored sessions')
    live.add_argument('--refine-visibility', action='store_true',
                      help='detect changes and filter new points with complete ray evidence '
                           '(recommended change mode; experimental)')
    live.add_argument('--assess-update', action='store_true',
                      help='with --store: after adding the session, assess whether it should '
                           'update the map (OUT/update_assessment/, as store assess)')
    live.add_argument('--rollback-unless-update', action='store_true',
                      help='with --store: assess the session and take it off the map again when '
                           'it changes nothing (keep) or does not fit the map (inspect)')
    store = sub.add_parser(
        'store', help='a long-term map store: info, export, rollback, and reviewed edits')
    store.add_argument('action', choices=['info', 'export', 'rollback', 'candidates', 'edit',
                                          'apply-edit', 'rollback-edit', 'review-pack',
                                          'displacement', 'assess'],
                       help='candidates: what the change evidence and the latest session '
                            'changed, as clusters to review; edit: keep or remove candidates or '
                            'boxes; apply-edit: an edit file (e.g. from the map editor); '
                            'rollback-edit: take the latest edit off the map; review-pack: the '
                            'file the map editor opens (--out); displacement: how far the surfaces '
                            'moved from one session to another (--from, --to, --out); assess: '
                            'whether a session should update the map, and where (--session, '
                            '--out)')
    store.add_argument('store', help='map store directory')
    serve = sub.add_parser('serve', help='map server: share a long-term map store over HTTP '
                                         'with several robots (no authentication)')
    serve.add_argument('store', help='map store directory')
    serve.add_argument('--host', default='127.0.0.1', help='address to bind (default 127.0.0.1)')
    serve.add_argument('--port', type=int, default=8770)
    serve.add_argument('--no-export', dest='export', action='store_false',
                       help='do not rebuild the Autoware bundle after each pushed session')
    mcp = sub.add_parser('mcp', help='MCP server (stdio) for an agent to review a map store')
    mcp.add_argument('store', help='map store directory')
    mcp.add_argument('--author', default='agent:claude', help="'agent:<name>' (default)")
    mcp.add_argument('--propose-only', action='store_true',
                     help='write proposals for a person to apply instead of editing the store')
    mcp.add_argument('--min-voxels', type=int, default=5,
                     help='smallest candidate listed (0.15 m voxels)')
    store.add_argument('--out', help='export: bundle directory (default: STORE/export); '
                                     'assess: where to write report.md, summary.json, cells.csv')
    store.add_argument('--before', metavar='ID',
                       help='export: the map as it was before session ID (needs --out)')
    store.add_argument('--min-voxels', type=int, default=5,
                       help='candidates / edit: smallest cluster listed (0.15 m voxels)')
    store.add_argument('--author', help="edit: 'human:<name>' or 'agent:<name>'")
    store.add_argument('--reason', help='edit: why (kept with the edit)')
    store.add_argument('--remove', action='append', default=[], metavar='CANDIDATE',
                       help='edit: remove the points of a candidate')
    store.add_argument('--keep', action='append', default=[], metavar='CANDIDATE',
                       help='edit: keep the points of a candidate')
    store.add_argument('--remove-box', action='append', default=[], nargs=6, type=float,
                       metavar=('X0', 'Y0', 'Z0', 'X1', 'Y1', 'Z1'),
                       help='edit: remove the points inside a store-frame box')
    store.add_argument('--keep-box', action='append', default=[], nargs=6, type=float,
                       metavar=('X0', 'Y0', 'Z0', 'X1', 'Y1', 'Z1'),
                       help='edit: keep the points inside a store-frame box')
    store.add_argument('--file', help='apply-edit: the edit file (JSON)')
    store.add_argument('--from', dest='from_session', metavar='ID',
                       help='displacement: the earlier session')
    store.add_argument('--to', dest='to_session', metavar='ID',
                       help='displacement: the later session')
    store.add_argument('--session', metavar='ID',
                       help='assess: the session to assess (default: the latest)')
    store.add_argument('--cell-m', type=float, default=20.0,
                       help='assess: floor cell size in metres (default 20)')
    store.add_argument('--force', action='store_true',
                       help='apply-edit: apply an edit made on an older state of the store')
    share = sub.add_parser(
        'share-report', help='report.html and report.pdf of a map run, to share (a phone opens the PDF)')
    share.add_argument('out_dir', help='output of lidarslam-map run --engine core, or of map/live')
    share.add_argument('--lang', choices=['en', 'ja'], default='en', help='language of the report')
    share.add_argument('--html', help='where to write the HTML report (default OUT_DIR/report.html)')
    share.add_argument('--pdf', help='where to write the PDF report (default OUT_DIR/report.pdf)')
    colmap = sub.add_parser(
        'colmap', help='COLMAP scene for 3D Gaussian Splatting from a camera log and a run')
    colmap.add_argument('log', help='rosbag2 directory or ROS 1 .bag file with the camera')
    colmap.add_argument('--run', required=True,
                        help='output of map/live on the same log (trajectory_optimized.tum, '
                             'odometry_tum.txt, map.pcd)')
    colmap.add_argument('--image-topic', required=True,
                        help='sensor_msgs/msg/Image or CompressedImage topic')
    colmap.add_argument('--out', required=True, help='output directory')
    colmap.add_argument('--camera-info-topic',
                        help='CameraInfo topic (default: the image topic\'s camera_info)')
    colmap.add_argument('--base-frame', default='base_link',
                        help='frame the run tracks (the odometry base_frame)')
    colmap.add_argument('--camera-frame',
                        help='camera optical frame in /tf_static (default: CameraInfo frame_id)')
    colmap.add_argument('--extrinsic', type=float, nargs=7,
                        metavar=('X', 'Y', 'Z', 'QX', 'QY', 'QZ', 'QW'),
                        help='camera optical frame in the base frame, instead of /tf_static')
    colmap.add_argument('--every', type=int, default=1, help='keep every N-th image')
    colmap.add_argument('--scale', type=float, default=1.0, help='resize images by this factor')
    colmap.add_argument('--points', type=int, default=400000,
                        help='at most this many initial points')
    colmap.add_argument('--max-depth', type=float, default=40.0,
                        help='initial points within this range of a camera')
    colmap.add_argument('--depth-lidar-topic',
                        help='PointCloud2 topic: also write OUT/depth_priors/<image>.bin, the '
                             'nearest scan projected into each image (depth-supervised 3DGS)')
    colmap.add_argument('--lidar-frame',
                        help='LiDAR frame in /tf_static (default: the scans\' frame_id)')
    colmap.add_argument('--lidar-extrinsic', type=float, nargs=7,
                        metavar=('X', 'Y', 'Z', 'QX', 'QY', 'QZ', 'QW'),
                        help='LiDAR frame in the base frame, instead of /tf_static')
    colmap.add_argument('--depth-max', type=float, default=80.0,
                        help='LiDAR depths beyond this are dropped (m)')
    from lidarslam.quality_cli import add_parsers as add_check_parsers
    add_check_parsers(sub)
    join = sub.add_parser(
        'join', help='multi-session join of backend inputs and their offline runs (no ROS 2)')
    join.add_argument('--params', action='append', default=[],
                      help='graph_based_slam parameter file; repeat to layer files')
    join.add_argument('-p', '--param', action='append', default=[], metavar='NAME:=VALUE',
                      help='parameter, as ROS 2 -p (YAML value): session_bag_paths, '
                           'session_backend_dirs, output_dir, ...')
    args = parser.parse_args(argv)

    if args.command == 'inspect':
        with SensorLog(args.log) as log:
            for topic in log.topics():
                mark = '*' if topic.msgtype in SUPPORTED_TYPES else ' '
                print(f'{mark} {topic.name}  {topic.msgtype}  {topic.count}')
        print('* = read by the mapping pipeline')
    elif args.command == 'odometry':
        from lidarslam.odometry import load_parameters, run
        params = load_parameters(args.params)
        if args.lidar_topic:
            params['lidar_topic'] = args.lidar_topic
        if args.imu_topic:
            params['imu_topic'] = args.imu_topic
        summary = run(args.log, params, args.out, run_name=args.run_name)
        print(json.dumps(summary, indent=2))
    elif args.command == 'backend':
        from lidarslam import backend as backend_module
        from lidarslam.params import apply_overrides
        params = apply_overrides(backend_module.load_parameters(*args.params), args.param)
        summary = backend_module.run(args.log, params, args.out)
        print(json.dumps(summary, indent=2))
    elif args.command == 'map':
        from lidarslam import backend as backend_module, mapping as mapping_module
        from lidarslam.odometry import load_parameters as load_odometry_parameters
        from lidarslam.params import apply_overrides
        odometry_params = load_odometry_parameters(args.odometry_params)
        if args.lidar_topic:
            odometry_params['lidar_topic'] = args.lidar_topic
        if args.imu_topic:
            odometry_params['imu_topic'] = args.imu_topic
        backend_params = apply_overrides(
            backend_module.load_parameters(*args.backend_params), args.param)
        summary = mapping_module.run(args.log, odometry_params, backend_params, args.out,
                                     backend_input=args.backend_input)
        print(json.dumps(summary, indent=2))
    elif args.command == 'live':
        from lidarslam import backend as backend_module, live as live_module
        from lidarslam.odometry import load_parameters as load_odometry_parameters
        from lidarslam.params import apply_overrides
        backend_params = apply_overrides(
            backend_module.load_parameters(*args.backend_params), args.param)
        def run(store):
            return live_module.replay(
                args.log, load_odometry_parameters(args.odometry_params), backend_params, args.out,
                realtime=args.realtime, speed=args.speed, store=store,
                initial_pose=args.initial_pose, relocalize_anywhere=args.relocalize_anywhere,
                track_store=args.track_store, track_shared_surfaces=args.track_shared_surfaces,
                detect_changes=args.detect_changes, filter_new_points=args.filter_new_points,
                start_near_first_submap=args.start_near_first_submap,
                refine_visibility=args.refine_visibility, max_height_drift=args.max_height_drift,
                correct_tilt=args.correct_tilt, height_profile=args.height_profile,
                assess_update=args.assess_update,
                rollback_unless_update=args.rollback_unless_update)

        if args.map_server:
            if not args.store:
                parser.error('--map-server needs --store (the local mirror)')
            from lidarslam.map_server import live_session
            summary = live_session(args.map_server, args.store, run)
        else:
            summary = run(args.store)
        print(json.dumps(summary, indent=2))
    elif args.command == 'share-report':
        from lidarslam.share_report import main_args
        return main_args(args)
    elif args.command == 'colmap':
        from lidarslam.gsplat_export import export
        summary = export(args.log, args.run, args.out, args.image_topic,
                         camera_info_topic=args.camera_info_topic, base_frame=args.base_frame,
                         camera_frame=args.camera_frame, extrinsic=args.extrinsic,
                         every=args.every, scale=args.scale, points=args.points,
                         max_depth=args.max_depth, depth_lidar_topic=args.depth_lidar_topic,
                         lidar_frame=args.lidar_frame, lidar_extrinsic=args.lidar_extrinsic,
                         depth_max=args.depth_max)
        report = {'images': summary.images, 'points': summary.points,
                  'camera': summary.camera.line(), 'out': str(summary.out)}
        if args.depth_lidar_topic:
            report['depth_priors'] = summary.depth_priors
            report['depth_coverage'] = round(summary.depth_coverage, 4)
        print(json.dumps(report, indent=2))
    elif args.command == 'serve':
        from lidarslam.map_server import MapServer
        server = MapServer(args.store, args.host, args.port, export=args.export,
                           log=lambda message: print(message, flush=True))
        print(f'serving {args.store} on http://{args.host}:{server.port}', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            server.shutdown()
    elif args.command == 'mcp':
        from lidarslam.mcp_server import build_server
        build_server(args.store, args.author, args.propose_only, args.min_voxels).run('stdio')
    elif args.command == 'store':
        from lidarslam.store import Store
        map_store = Store.open(args.store)
        if args.action in ('candidates', 'edit', 'apply-edit', 'rollback-edit', 'review-pack'):
            return _store_review(map_store, args)
        if args.action == 'displacement':
            from lidarslam import displacement
            if not (args.from_session and args.to_session and args.out):
                parser.error('displacement needs --from, --to and --out')
            points = displacement.session_points(map_store, [args.from_session, args.to_session])
            result = displacement.displacement(points[args.from_session], points[args.to_session])
            summary = {'from': args.from_session, 'to': args.to_session,
                       **displacement.summarize(result)}
            displacement.write(result, summary, args.out)
            print(json.dumps({k: v for k, v in summary.items() if k != 'cells'}, indent=2))
        elif args.action == 'assess':
            from lidarslam import update_assessment
            summary = update_assessment.assess(map_store, args.session,
                                               {'cell_m': args.cell_m})
            if args.out:
                update_assessment.write(summary, args.out)
            print(json.dumps({k: v for k, v in summary.items()
                              if k not in ('all_cells', 'changed_cells', 'params')}, indent=2))
            print(update_assessment.NEXT_STEPS[summary['recommendation']])
        elif args.action == 'export':
            print(map_store.export(args.out, before=args.before))
        elif args.action == 'rollback':
            print(json.dumps(map_store.rollback(), indent=2))
        else:
            print(json.dumps({'store': str(map_store.path), 'frame': map_store.frame,
                              'sessions': map_store.sessions, 'edits': map_store.edits},
                             indent=2))
    elif args.command in ('check-mesh', 'check-bim'):
        from lidarslam.quality_cli import main_args as check_main
        return check_main(args)
    elif args.command == 'join':
        from lidarslam import multisession
        from lidarslam.params import apply_overrides
        params = apply_overrides(multisession.load_parameters(*args.params), args.param)
        return multisession.run(params)
    return 0


if __name__ == '__main__':
    sys.exit(main())
