"""Live mapping without ROS 2: feed IMU and LiDAR messages as they arrive, get poses as they go.

A :class:`Session` is the one-pass mapping (:mod:`lidarslam.mapping`) driven message by message
instead of over a log: RKO-LIO registers each scan, its deskewed scan and odometry go to the
graph_based_slam backend at once, and the backend reports every scan's *live* pose: the odometry
pose corrected by the latest pose-graph optimization its background worker has finished, which
is what a robot could use at that moment (the backend's causal trajectory,
``trajectory_causal.tum``). :meth:`Session.finish` runs the backend's remaining stages and writes
the same files as ``python -m lidarslam map``. With ``store`` (:class:`lidarslam.store.Store`) the
finished session is added to that long-term map store and, as its first session, exported as the
store's Autoware bundle (milestone L2).

:func:`replay` plays a sensor log into a session, at the sensor's rate with ``realtime`` (the
playback waits for each message's log time), and records how far behind the data the poses came.
This is the "live" mode of docs/roadmap/long-term-mapping-2026-11.md (milestone L1).
"""

from __future__ import annotations

import gc
import json
from pathlib import Path
import sys
import time
from typing import Any, Callable

import numpy as np

from lidarslam import _core
from lidarslam.io import IMU, NAV_SAT_FIX, POINT_CLOUD2, SensorLog
from lidarslam.mapping import deskewed_cloud, odometry_message
from lidarslam.odometry import make_driver
from lidarslam.params import overridden_names, warn_unread_overrides
from lidarslam.store import SessionRefused, Store

# An update whose submaps stand more than this far above or below the stored sessions' (95th
# percentile where the paths overlap) is not added to the store (lidarslam.height_check).
MAX_HEIGHT_DRIFT_M = 1.5

LivePose = dict[str, Any]


class Session:
    """One live mapping session.

    ``odometry_params``: the RKO-LIO node's parameters; ``backend_params``: graph_based_slam's (as
    for :func:`lidarslam.mapping.run`). ``on_pose(pose)`` gets every scan's live pose as a dict:
    ``stamp_sec``, ``odometry`` and ``map`` (``[x, y, z, qx, qy, qz, qw]``), ``new_submap``,
    ``submaps``, ``corrections_applied``. The backend writes its files to ``out_dir`` at
    :meth:`finish`; with ``store`` (a :class:`lidarslam.store.Store` or its path, created when
    missing) the session is also added to that map store. ``initial_pose`` places the new
    odometry frame in an existing store as position and quaternion. After startup registration
    is accepted, subsequent callbacks also carry ``store_pose`` and ``store_frame``.
    ``track_store`` enables experimental inter-session factors after startup and stores the
    resulting absolute submap poses with the session.
    ``track_shared_surfaces`` enables tracking and uses geometry seen in multiple stored
    sessions when a shared registration target can be built.
    ``detect_changes`` accumulates removal evidence from anchored keyframe scans; with
    ``correct_tilt`` or ``height_profile`` they are traced before the commit, where the
    corrected session places them.
    ``filter_new_points`` also masks new voxels without repeated scan support in exports.
    ``refine_visibility`` also counts free space before the first hit for new submaps.
    ``max_height_drift`` (metres; None or 0 turns it off) keeps an anchored session out of the
    store when its submaps disagree in height with the stored sessions where the paths overlap
    (:mod:`lidarslam.height_check`); its outputs stay in ``out_dir`` and the summary says why.
    ``correct_tilt`` first corrects an anchored session's store transform by the roll, pitch and
    height that best fit its submaps to the stored sessions' where the paths overlap
    (:func:`lidarslam.height_check.correct`; not with store tracking, whose submap poses are
    stored as tracked).
    ``height_profile`` then also lowers each submap by a height offset fitted along the session
    (:func:`lidarslam.height_check.profile`), for drift that grows inside it.
    ``start_near_first_submap`` searches for a verified startup pose within 5 m of the first
    stored submap, when the operator knows that the recording starts in that area.
    ``relocalize_anywhere`` searches every stored keyframe for as long as the session runs
    and anchors once two keyframes agree on the session's place in the store.
    ``background_search`` runs those searches, and the backend's loop search and graph
    optimizations, on worker threads, so a slow search does not stall tracking; the anchor and the
    live corrections then depend on wall-clock timing (a replay with it is not deterministic,
    though the backend's loop edges and final outputs are unchanged). :func:`replay` turns it on
    with ``realtime``.
    """

    def __init__(self, odometry_params: dict[str, Any], backend_params: dict[str, Any],
                 out_dir: str | Path, on_pose: Callable[[LivePose], None] | None = None,
                 log: Callable[[str, str], None] | None = None,
                 store: Store | str | Path | None = None,
                 initial_pose: list[float] | None = None,
                 track_store: bool = False, track_shared_surfaces: bool = False,
                 detect_changes: bool = False, filter_new_points: bool = False,
                 start_near_first_submap: bool = False, refine_visibility: bool = False,
                 relocalize_anywhere: bool = False, background_search: bool = False,
                 max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
                 correct_tilt: bool = True, height_profile: bool = True,
                 assess_update: bool = False, rollback_unless_update: bool = False):
        filter_new_points = filter_new_points or refine_visibility
        detect_changes = detect_changes or filter_new_points
        if sum([initial_pose is not None, start_near_first_submap, relocalize_anywhere]) > 1:
            raise ValueError('choose one of initial_pose, start_near_first_submap and '
                             'relocalize_anywhere')
        localize = initial_pose is not None or start_near_first_submap or relocalize_anywhere
        if (track_store or track_shared_surfaces) and not localize:
            raise ValueError('store tracking requires a startup pose or launch-area search')
        self.out = Path(out_dir)
        self._store = (store if isinstance(store, Store) or store is None
                       else Store.open_or_create(store))
        if detect_changes and (self._store is None or (self._store.sessions and not localize)):
            raise ValueError('detect_changes requires a store and startup localization for updates')
        self._log = log
        self._odometry_params = dict(odometry_params)
        self.out.mkdir(parents=True, exist_ok=True)
        odometry_params = dict(odometry_params)
        odometry_params['publish_deskewed_scan'] = True
        overrides = overridden_names(backend_params)
        backend_params = dict(backend_params)
        extrinsic = odometry_params.get('extrinsic_lidar2base_quat_xyzw_xyz')
        if extrinsic is not None:
            backend_params['extrinsic_lidar2base_quat_xyzw_xyz'] = [float(v) for v in extrinsic]
        self._startup = None
        self._windows = None
        self._changes = None
        self._change_rows = None
        if self._store is not None and hasattr(_core, 'StoreRelocalizer'):
            from lidarslam.relocalization import KeyframeWindows
            lidar_pose = (list(extrinsic[4:]) + list(extrinsic[:4]) if extrinsic is not None
                          else [0., 0., 0., 0., 0., 0., 1.])
            self._windows = KeyframeWindows(lidar_pose, self.out)
        if localize:
            if self._store is None or not self._store.sessions:
                raise ValueError('startup localization requires a store with a committed session')
            from lidarslam.relocalization import StartupRelocalization
            aligned = self._store._aligned_sessions()
            self._startup = StartupRelocalization(aligned, initial_pose,
                                                   track=track_store or track_shared_surfaces,
                                                   shared_surfaces=track_shared_surfaces,
                                                   anywhere=relocalize_anywhere,
                                                   background=background_search)
            if detect_changes:
                from lidarslam.map_changes import MapChanges
                self._changes = MapChanges([path for path, _ in aligned],
                                           self._startup.matcher.session_poses(),
                                           self._windows.extrinsic, filter_new_points,
                                           refine_visibility)
        self._track_shared_surfaces = track_shared_surfaces
        self._max_height_drift = max_height_drift
        # After the commit: whether the session should update the map
        # (lidarslam.update_assessment), and with rollback_unless_update, take it off the map
        # again when it should not.
        self._assess_update = assess_update or rollback_unless_update
        self._rollback_unless_update = rollback_unless_update
        if self._assess_update and self._store is None:
            raise ValueError('assess_update requires a store')
        self._correct_tilt = correct_tilt and not (track_store or track_shared_surfaces)
        self._height_profile = height_profile and not (track_store or track_shared_surfaces)
        if self._changes is not None:
            # The change evidence is traced where the session is committed, after the corrections.
            self._changes.defer = self._correct_tilt or self._height_profile
        backend_params.setdefault('offline_map_bundle', True)
        backend_params.setdefault('bag_path', str(self.out / 'live'))
        backend_params['output_dir'] = str(self.out)
        backend_params['causal_trajectory_output'] = True
        # The store keeps these parameters for later replays; the worker thread is a property of
        # this live run only.
        self._backend_params = backend_params
        if background_search:
            backend_params = {**backend_params, 'background_loop_search': True}

        self._base_frame = str(odometry_params.get('base_frame', ''))
        self._odom_frame = str(odometry_params.get('odom_frame') or 'odom')
        self._lidar_frame = str(odometry_params.get('lidar_frame') or '')
        self._driver = make_driver(odometry_params)
        self._pipeline = _core.BackendPipeline(backend_params, log)
        if not self._pipeline.configure():
            raise RuntimeError('the backend could not be configured (see its log)')
        warn_unread_overrides(overrides, self._pipeline.requested_parameters, log)
        self._on_pose = on_pose
        self._pipeline.set_live_pose_listener(self._pose)
        if self._store is not None:
            self._pipeline.keep_session_map(True)
        self._pipeline.begin()
        self.poses: list[LivePose] = []
        self.imu_messages = 0
        self.lidar_messages = 0
        self._finished = False

    @property
    def lidar_topic(self) -> str:
        return self._driver.lidar_topic

    @property
    def imu_topic(self) -> str:
        return self._driver.imu_topic

    @property
    def uses_gnss(self) -> bool:
        return self._pipeline.uses_gnss

    @property
    def gnss_topic(self) -> str:
        return self._pipeline.gnss_topic

    def decide_exploration(self, x: float, y: float) -> dict[str, Any]:
        """Return the explorer's next goal for a robot at (x, y) in the odometry frame.

        Needs the backend parameters ``pose_uncertainty_timeline`` and
        ``active_exploration_timeline`` (and no background search). The dict has ``status``
        (``goal``, ``exploration_done``, ``no_reachable_goal``, ``disabled``, ``no_submaps``),
        ``kind``, ``goal``, ``path`` (odometry frame), ``path_length``, ``revisit_mode``,
        ``newest_sigma`` and counts.
        """
        return self._pipeline.decide_exploration(x, y)

    def reject_exploration_goal(self, x: float, y: float) -> None:
        """Tell the explorer that the robot could not reach this goal (odometry frame)."""
        self._pipeline.reject_exploration_goal(x, y)

    def exploration_grid(self) -> dict[str, Any]:
        """Return the explorer's coverage grid (see ``decide_exploration``).

        ``cells`` holds bytes, 0 unknown / 1 free / 2 occupied, row by row (y outer) from cell
        (``x0``, ``y0``); a cell's integer coordinates are floor(world / ``resolution``).
        """
        return self._pipeline.exploration_grid()

    def _pose(self, pose: LivePose) -> None:
        if self._startup is not None:
            if self._startup.transform is not None:
                pose['store_pose'] = self._startup.store_pose(pose['map'])
                pose['store_frame'] = self._store.frame
        if pose['new_submap']:
            if self._windows is not None:
                self._windows.add_keyframe(pose)
            if self._startup is not None:
                self._startup.add_keyframe(pose)
        self.poses.append(pose)
        if self._on_pose is not None:
            self._on_pose(pose)

    def _forward(self) -> None:
        for output in self._driver.take_outputs():
            if self._windows is not None:
                self._windows.add_scan(output)
            lidar_frame = self._lidar_frame.lstrip('/')
            previous_count = len(self.poses)
            # The ROS 2 offline node publishes the frame first, then the odometry.
            self._pipeline.add_cloud(deskewed_cloud(output, lidar_frame))
            self._pipeline.add_odometry(odometry_message(output, self._odom_frame,
                                                         self._base_frame))
            if self._windows is not None:
                stamp = output['time_ns'] * 1e-9
                for window in self._windows.advance(stamp):
                    if self._startup is not None:
                        self._startup.observe(stamp, *window)
            if self._changes is not None:
                pose = self.poses[-1] if len(self.poses) > previous_count else None
                self._changes.observe(pose, output['deskewed_scan'], self._startup)

    def add_imu(self, imu: Any) -> None:
        """An IMU message (``lidarslam._core.Imu``, as :class:`lidarslam.io.SensorLog` reads)."""
        if self._startup is not None:
            self._startup.receive(imu.header)
        self._driver.add_imu(imu)
        self.imu_messages += 1
        self._forward()

    def add_lidar(self, cloud: Any) -> None:
        """A LiDAR scan (``lidarslam._core.PackedCloud`` with per-point time)."""
        if self._startup is not None:
            self._startup.receive(cloud.header)
        if not self._lidar_frame:
            self._lidar_frame = cloud.header.frame_id
        self._driver.add_lidar(cloud)
        self.lidar_messages += 1
        self._forward()

    def add_gnss_fix(self, fix: Any) -> None:
        """A NavSatFix of the backend's ``gnss_topic`` (used with ``use_gnss``)."""
        self._pipeline.add_gnss_fix(fix)

    def _write_store_session(self, directory: str) -> int:
        count = self._pipeline.write_session_map(directory)
        if self._windows is not None:
            self._windows.write(directory)
        if self._startup is not None and self._startup.track:
            self._startup.write(directory, count)
        if self._change_rows is not None:
            self._changes.write(directory, self._change_rows)
        return count

    def changes(self) -> dict[str, Any]:
        """Return the current evidence for the committed reference sessions."""
        if self._changes is None:
            return {'references': [], 'rows': []}
        return {'references': list(self._changes.references), 'rows': self._changes.rows()}

    def finish(self) -> dict[str, Any]:
        """Runs the backend's remaining stages and writes its files; returns a summary."""
        if self._finished:
            raise RuntimeError('the session is already finished')
        self._finished = True
        if self._startup is not None:
            self._startup.close()
        self._driver.write_tum(str(self.out / 'odometry_tum.txt'))
        if not self._pipeline.finish():
            raise RuntimeError('the backend failed (see its log)')
        if self._windows is not None:
            for _ in self._windows.advance(float('inf')):
                pass
        summary = {
            'output_dir': str(self.out),
            'live_poses': len(self.poses),
            'imu_messages': self.imu_messages,
            'lidar_messages': self.lidar_messages,
            'dropped_trailing_frames': self._driver.pending_lidar_frames,
        }
        if self._store is not None:
            info = {'live_poses': len(self.poses), 'lidar_messages': self.lidar_messages,
                    'first_stamp_sec': self.poses[0]['stamp_sec'] if self.poses else None,
                    'last_stamp_sec': self.poses[-1]['stamp_sec'] if self.poses else None}
            if self._startup is not None:
                summary['store_start_stamp_sec'] = self._startup.first_stamp
                summary['store_anchor_stamp_sec'] = self._startup.anchor_stamp
                if self._startup.track:
                    summary['store_tracking_observations'] = self._startup.tracking_observations
                if self._track_shared_surfaces:
                    shared_count = self._startup.shared_observations
                    info['shared_surface_observations'] = shared_count
                    summary['store_shared_surface_observations'] = shared_count
                if self._startup.transform is not None:
                    info['store_from_session'] = self._startup.transform.tolist()
                    summary['store_from_session'] = info['store_from_session']
                    if self._changes is not None:
                        info['map_change_evidence'] = True
                        if self._changes.refined_visibility:
                            info['map_change_refined_visibility'] = True
                        if not self._changes.defer:
                            self._change_rows = self._changes.rows()
                            summary['store_removed_voxels'] = int(
                                (self._change_rows[:, 8] == 2).sum())
            before_commit = None
            if ((self._correct_tilt or self._height_profile or self._max_height_drift) and
                    info.get('store_from_session') is not None):
                aligned = self._store._aligned_sessions()

                def before_commit(directory: str) -> dict[str, Any] | None:
                    from lidarslam.height_check import check, correct, profile, submap_poses
                    updates = None
                    deferred = self._changes is not None and self._changes.defer
                    if deferred:
                        anchored = submap_poses([directory], [info['store_from_session']])[0]
                    if self._correct_tilt:
                        result = correct(aligned, directory, info['store_from_session'])
                        summary['store_tilt_correction'] = {
                            k: v for k, v in result.items() if k != 'store_from_session'}
                        if result['corrected']:
                            updates = {'store_from_session': result['store_from_session'],
                                       'store_from_session_uncorrected':
                                           info['store_from_session'],
                                       'store_tilt_correction':
                                           summary['store_tilt_correction']}
                            summary['store_from_session'] = result['store_from_session']
                    transform = (updates or info)['store_from_session']
                    if self._height_profile:
                        result = profile(aligned, directory, transform)
                        summary['store_height_profile'] = result
                        if result['corrected']:
                            updates = {**(updates or {}), 'store_height_profile': result}
                    if self._max_height_drift:
                        result = check(aligned, directory, transform, self._max_height_drift)
                        summary['store_height_check'] = result
                        if result['refused']:
                            raise SessionRefused(
                                f"{result['p95_abs_dz_m']} m height difference (95th percentile "
                                f"over {result['compared_submaps']} submaps) to the stored "
                                f"sessions, above {self._max_height_drift} m")
                    if deferred:
                        corrections = None
                        if updates:
                            placed = submap_poses([directory], [transform])[0]
                            corrections = placed @ np.linalg.inv(anchored)
                        self._changes.trace(corrections)
                        self._change_rows = self._changes.rows()
                        self._changes.write(directory, self._change_rows)
                        summary['store_removed_voxels'] = int(
                            (self._change_rows[:, 8] == 2).sum())
                    return updates
            summary['store'] = str(self._store.path)
            try:
                entry = self._store.add_session(self._write_store_session,
                                                self._odometry_params, self._backend_params, info,
                                                export=False, log=self._log,
                                                before_commit=before_commit)
            except SessionRefused as refused:
                summary['store_refused'] = str(refused)
                if self._log is not None:
                    self._log('WARN', f'store: session not added: {refused}')
                return summary
            summary['store_session'] = entry['id']
            if self._changes is not None and self._changes.suppressed_new_voxels is not None:
                summary['store_suppressed_new_voxels'] = self._changes.suppressed_new_voxels
            # The export reads every stored session again: release what this session holds of
            # the store first (the relocalizer's keyframes, the change evidence, the backend).
            if self._startup is not None:
                self._startup.release()
            self._changes = self._change_rows = self._windows = self._pipeline = None
            gc.collect()
            _core.release_free_memory()
            if self._assess_update and self._assess(entry['id'], summary):
                return summary
            self._store.export_if_aligned(log=self._log)
        return summary

    def _assess(self, session_id: str, summary: dict[str, Any]) -> bool:
        """Assesses the committed session (``store_update`` in the summary, the report in
        ``update_assessment/``); with ``rollback_unless_update``, takes it off the map when it
        should not update it. Returns whether it was taken off (the store is then exported)."""
        from lidarslam import update_assessment
        if len(self._store.sessions) < 2:
            summary['store_update'] = {'recommendation': 'first_session'}
            return False
        try:
            assessment = update_assessment.assess(self._store, session_id)
        except ValueError as error:  # not anchored: nothing to compare in the store frame
            summary['store_update'] = {'error': str(error)}
            if self._log is not None:
                self._log('WARN', f'store: update not assessed: {error}')
            return False
        report = update_assessment.write(assessment, self.out / 'update_assessment')
        recommendation = assessment['recommendation']
        summary['store_update'] = {'recommendation': recommendation,
                                   'reasons': assessment['reasons'],
                                   'cells': assessment['cells'],
                                   'voxels': assessment['voxels'], 'report': str(report)}
        if self._log is not None:
            level = 'INFO' if recommendation in ('keep', 'update') else 'WARN'
            self._log(level, f'store: session {session_id}: {recommendation} '
                             f'({"; ".join(assessment["reasons"])})')
        if not self._rollback_unless_update or recommendation not in ('keep', 'inspect'):
            return False
        if self._store.sessions[-1]['id'] != session_id:
            # Another robot committed since: a rollback would take its session off instead.
            summary['store_update']['rollback_skipped'] = 'a later session was committed'
            return False
        self._store.rollback()
        summary['store_session_rolled_back'] = summary.pop('store_session')
        if self._log is not None:
            self._log('INFO', f'store: session {session_id} taken off the map ({recommendation})')
        return True


def optimized_poses(stamps: np.ndarray, poses: np.ndarray, keyframes: Path) -> np.ndarray:
    """The live ``poses`` (N x 4 x 4, at ``stamps``) moved as the backend's optimization moved
    the keyframe nearest each in time (``keyframes``: its TUM trajectory, keyframes at live
    stamps); unchanged without it."""
    if not keyframes.is_file():
        return poses
    from lidarslam.relocalization import pose_matrix
    rows = np.loadtxt(keyframes, ndmin=2)
    if not len(rows):
        return poses

    def nearest(sorted_stamps, wanted):
        at = np.searchsorted(sorted_stamps, wanted).clip(0, len(sorted_stamps) - 1)
        before = (at - 1).clip(0)
        closer = np.abs(sorted_stamps[before] - wanted) < np.abs(sorted_stamps[at] - wanted)
        return np.where(closer, before, at)

    correction = np.array([pose_matrix(r[1:]) for r in rows]) @ np.linalg.inv(
        poses[nearest(stamps, rows[:, 0])])
    return correction[nearest(rows[:, 0], stamps)] @ poses


def replay(log_path: str | Path, odometry_params: dict[str, Any],
           backend_params: dict[str, Any], out_dir: str | Path, realtime: bool = False,
           speed: float = 1.0, log: Callable[[str, str], None] | None = None,
           store: Store | str | Path | None = None,
           initial_pose: list[float] | None = None,
           track_store: bool = False, track_shared_surfaces: bool = False,
           detect_changes: bool = False, filter_new_points: bool = False,
           start_near_first_submap: bool = False, refine_visibility: bool = False,
           relocalize_anywhere: bool = False,
           max_height_drift: float | None = MAX_HEIGHT_DRIFT_M,
           correct_tilt: bool = True, height_profile: bool = True,
           assess_update: bool = False, rollback_unless_update: bool = False
           ) -> dict[str, Any]:
    """Plays a sensor log into a :class:`Session` and writes its live trajectory and timing.

    With ``realtime`` each message is handed over no earlier than its log time after the first
    message, divided by ``speed``. Writes ``trajectory_live.tum`` (the live poses) and
    ``live_timing.json``. With ``realtime`` it records each pose's ``lag``: the wall time from
    the moment the pose's data time (the scan's end) was reached in the playback to the moment
    the pose was available; a live system keeps up when the lag stays small and does not grow.
    Store and tracking options are as for :class:`Session`. Once anchored,
    writes ``trajectory_store.tum`` for the poses available in the store frame after that decision;
    once committed, ``trajectory_committed.tum`` for every pose in the store frame as the session
    was committed (moved with the backend's optimized keyframes, its height corrections applied:
    the trajectory along the exported map).
    Processing time includes reading and dispatching sensor records and excludes playback sleep.
    Peak RSS is measured for the entire process on Linux and macOS.
    """
    out = Path(out_dir)
    lags: list[float] = []
    clock = {'wall_start': time.monotonic(), 'log_start_sec': None}
    anchor_wall_sec = None
    active_seconds = 0.0

    def on_pose(pose: LivePose) -> None:
        if realtime and clock['log_start_sec'] is not None:
            reached = clock['wall_start'] + (pose['stamp_sec'] - clock['log_start_sec']) / speed
            lags.append(time.monotonic() - reached)

    session = Session(odometry_params, backend_params, out, on_pose=on_pose, log=log,
                      store=store, initial_pose=initial_pose, track_store=track_store,
                      track_shared_surfaces=track_shared_surfaces, detect_changes=detect_changes,
                      filter_new_points=filter_new_points,
                      start_near_first_submap=start_near_first_submap,
                      relocalize_anywhere=relocalize_anywhere,
                      background_search=realtime,
                      refine_visibility=refine_visibility,
                      max_height_drift=max_height_drift, correct_tilt=correct_tilt,
                      height_profile=height_profile, assess_update=assess_update,
                      rollback_unless_update=rollback_unless_update)
    topics = [session.lidar_topic, session.imu_topic]
    with SensorLog(log_path) as sensor_log:
        types = {t.name: t.msgtype for t in sensor_log.topics()}
        for topic, expected in ((session.lidar_topic, POINT_CLOUD2), (session.imu_topic, IMU)):
            if types.get(topic) != expected:
                raise KeyError(f'{topic}: not a {expected} topic of {log_path}')
        gnss = session.uses_gnss and types.get(session.gnss_topic) == NAV_SAT_FIX
        if gnss:
            topics.append(session.gnss_topic)
        log_start = None
        clock['wall_start'] = time.monotonic()
        dispatched = clock['wall_start']
        for record in sensor_log.records(topics):
            active_seconds += time.monotonic() - dispatched
            if log_start is None:
                log_start = record.log_time_ns
                clock['log_start_sec'] = log_start * 1e-9
            if realtime:
                due = clock['wall_start'] + (record.log_time_ns - log_start) * 1e-9 / speed
                delay = due - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            dispatch_start = time.monotonic()
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            elif record.topic == session.lidar_topic:
                session.add_lidar(record.message)
            else:
                session.add_gnss_fix(record.message)
            if (session._startup is not None and anchor_wall_sec is None and
                    session._startup.anchor_stamp is not None):
                anchor_wall_sec = time.monotonic() - clock['wall_start']
            dispatched = time.monotonic()
            active_seconds += dispatched - dispatch_start
    data_sec = 0.0
    if session.poses:
        data_sec = session.poses[-1]['stamp_sec'] - session.poses[0]['stamp_sec']
    wall_sec = time.monotonic() - clock['wall_start']
    summary = session.finish()
    if session._startup is not None:
        summary['store_anchor_wall_sec'] = anchor_wall_sec
    finish_sec = time.monotonic() - clock['wall_start'] - wall_sec

    with (out / 'trajectory_live.tum').open('w', encoding='utf-8') as handle:
        for pose in session.poses:
            handle.write(' '.join(f'{v:.9f}' for v in (pose['stamp_sec'], *pose['map'])) + '\n')
    if session._startup is not None:
        store_poses = [pose for pose in session.poses if 'store_pose' in pose]
        path = out / 'trajectory_store.tum'
        if store_poses:
            with path.open('w', encoding='utf-8') as handle:
                for pose in store_poses:
                    handle.write(' '.join(f'{v:.9f}' for v in
                                          (pose['stamp_sec'], *pose['store_pose'])) + '\n')
        else:
            path.unlink(missing_ok=True)
        committed = out / 'trajectory_committed.tum'
        committed.unlink(missing_ok=True)
        if summary.get('store_session') and store_poses:
            from lidarslam.relocalization import pose_matrix
            from scipy.spatial.transform import Rotation
            poses = optimized_poses(
                np.array([p['stamp_sec'] for p in session.poses]),
                np.array([pose_matrix(p['map']) for p in session.poses]),
                out / 'trajectory_optimized.tum')
            placed = session._store.committed_trajectory(summary['store_session'], poses)
            quat = Rotation.from_matrix(placed[:, :3, :3]).as_quat()
            with committed.open('w', encoding='utf-8') as handle:
                for pose, xyz, q in zip(session.poses, placed[:, :3, 3], quat):
                    values = (pose['stamp_sec'], *xyz, *q)
                    handle.write(' '.join(f'{v:.9f}' for v in values) + '\n')
    lags.sort()

    def percentile(values: list[float], q: float) -> float:
        return values[min(len(values) - 1, int(q * len(values)))] if values else 0.0

    peak_rss_mib = None
    if sys.platform in ('linux', 'darwin'):
        import resource
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        peak_rss_mib = rss / (1024 ** (2 if sys.platform == 'darwin' else 1))
    stats = {
        'realtime': realtime, 'speed': speed, 'live_poses': len(session.poses),
        'data_seconds': round(data_sec, 3), 'stream_wall_seconds': round(wall_sec, 3),
        'finish_wall_seconds': round(finish_sec, 3),
        'processing_wall_seconds': round(active_seconds, 3),
        'mean_processing_seconds_per_scan': (
            active_seconds / session.lidar_messages if session.lidar_messages else None),
        'process_peak_rss_mib': peak_rss_mib,
        'lag_seconds': ({'p50': percentile(lags, 0.5), 'p95': percentile(lags, 0.95),
                         'max': lags[-1] if lags else 0.0} if realtime else None),
    }
    (out / 'live_timing.json').write_text(json.dumps(stats, indent=2) + '\n', encoding='utf-8')
    summary.update(stats)
    return summary
