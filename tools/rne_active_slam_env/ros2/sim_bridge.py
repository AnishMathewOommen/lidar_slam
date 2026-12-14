#!/usr/bin/env python3
"""ROS 2 bridge for the active SLAM simulator: the closed loop over ROS 2 topics.

Wraps the rne_active_slam_env process that run_closed_loop.py drives in process, and exposes it
as a robot: it publishes the Mid-360 cloud (``livox_ros_driver2`` layout) and IMU, ``/clock``
and a ``/bumper`` contact flag, and drives with ``/cmd_vel``. One 0.1 s frame is stepped every
``0.1 / real_time_factor`` s of wall time, so the SLAM nodes run as on a robot (not lockstep).

The ground truth is used for the metrics only, written to ``out_dir`` as run_closed_loop.py
writes them: ``frames.csv`` (truth, the SLAM pose from TF ``map`` <- ``livox_frame``,
coverage), and at the end ``metrics.json`` with coverage, distance, collisions, the live error
and the final map ATE of the trajectory the graph saves on ``/map_save``. The run ends when the
explorer reports ``exploration_done`` (or ``no_reachable_goal``) or at ``max_seconds``.

  python3.12 sim_bridge.py --ros-args -p world:=tunnel_loop -p seed:=1 -p out_dir:=/tmp/run
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
import tf2_ros

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from run_closed_loop import (  # noqa: E402  (the harness, one directory up)
    Coverage, Env, FRAME_S, final_map_ate, POINT_DTYPE, wrap, yaw_of)
from worlds import world_for  # noqa: E402

ACCEL_SCALE = 1.0  # the env sends g, as the Mid-360 driver does


def stamp_msg(stamp_ns: int):
    """Return a builtin_interfaces/Time for nanoseconds."""
    from builtin_interfaces.msg import Time
    return Time(sec=int(stamp_ns // 1_000_000_000), nanosec=int(stamp_ns % 1_000_000_000))


class SimBridge(Node):
    """The simulated robot as ROS 2 topics, plus the run's metrics."""

    def __init__(self):
        super().__init__('sim_bridge')
        self.world_name = self.declare_parameter('world', 'tunnel_loop').value
        self.seed = int(self.declare_parameter('seed', 1).value)
        self.pilaster_spacing = int(self.declare_parameter('pilaster_spacing', 30).value)
        self.max_seconds = float(self.declare_parameter('max_seconds', 900.0).value)
        rtf = float(self.declare_parameter('real_time_factor', 1.0).value)
        self.out = Path(self.declare_parameter('out_dir', '/tmp/active_slam_ros2').value)
        self.save_dir = Path(self.declare_parameter('save_dir', str(self.out / 'map')).value)
        self.out.mkdir(parents=True, exist_ok=True)

        world = world_for(self.world_name, self.seed, self.pilaster_spacing, 1.0)
        world_file = self.out / 'world.json'
        world_file.write_text(json.dumps(world, indent=1) + '\n', encoding='utf-8')
        self.env = Env(world_file)
        self.start = world['start']
        self.coverage = Coverage(world['free_region'])

        reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/livox/lidar', reliable)
        self.imu_pub = self.create_publisher(Imu, '/livox/imu', reliable)
        self.bumper_pub = self.create_publisher(Bool, '/bumper', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(String, '/exploration_status', self.on_status, 10)
        grid_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        grid_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(OccupancyGrid, '/exploration_grid', self.on_grid, grid_qos)
        self.grid = None
        self.snapshots: list[dict] = []  # for the GIF: the explorer's grid and the tracks
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.map_save = self.create_client(Empty, '/map_save')

        self.v = self.w = 0.0
        self.status = 'init'
        self.done_seen = False
        self.frame = 0
        self.max_frames = int(self.max_seconds / FRAME_S)
        self.distance = 0.0
        self.collisions = 0
        self.prev_truth = None
        self.errors: list[float] = []
        self.odom_errors: list[float] = []  # with map available: the odometry's own error
        self.truth_stamps: list[float] = []
        self.truth_xy: list[tuple[float, float]] = []
        self.coverage_90 = None
        self.finished = False
        self.pose_frame = None
        self.end_reason = ''
        self.frames = open(self.out / 'frames.csv', 'w', encoding='utf-8')
        self.frames.write('frame,t,truth_x,truth_y,truth_yaw,est_x,est_y,est_yaw,v,w,status,'
                          'kind,coverage,collided\n')
        self.timer = self.create_timer(FRAME_S / rtf, self.step)
        self.get_logger().info(
            f'{self.world_name} seed {self.seed}: {self.max_seconds:.0f} s budget, '
            f'real time x{rtf}, output {self.out}')

    def on_cmd(self, msg: Twist) -> None:
        self.v, self.w = float(msg.linear.x), float(msg.angular.z)

    def on_status(self, msg: String) -> None:
        self.status = msg.data
        if msg.data in ('exploration_done', 'no_reachable_goal'):
            self.done_seen = True

    def on_grid(self, msg: OccupancyGrid) -> None:
        self.grid = msg

    def snapshot(self, truth: tuple, est) -> None:
        """Keep the explorer's grid (odometry frame = the truth's start frame) every 5 s."""
        g = self.grid
        if g is None:
            return
        self.snapshots.append({
            't': self.frame * FRAME_S, 'x0': g.info.origin.position.x,
            'y0': g.info.origin.position.y, 'res': g.info.resolution,
            'w': g.info.width, 'h': g.info.height,
            'cells': np.asarray(g.data, dtype=np.int8).copy()})

    def slam_pose(self, frames=('map', 'odom')) -> tuple[float, float, float] | None:
        """Return the robot's pose in the first of these frames TF has, or None."""
        for frame in frames:
            try:
                t = self.tf_buffer.lookup_transform(frame, 'livox_frame', rclpy.time.Time())
            except tf2_ros.TransformException:
                continue
            q = t.transform.rotation
            self.pose_frame = frame
            return (t.transform.translation.x, t.transform.translation.y,
                    yaw_of([q.x, q.y, q.z, q.w]))
        return None

    def publish_frame(self, header: dict, points: np.ndarray, imu: np.ndarray) -> None:
        end_ns = int(header['stamp_ns'] + FRAME_S * 1e9)
        self.clock_pub.publish(Clock(clock=stamp_msg(end_ns)))
        for sample in imu:
            msg = Imu()
            msg.header.stamp = stamp_msg(int(sample['stamp']))
            msg.header.frame_id = 'livox_frame'
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0
            gx, gy, gz = (float(v) for v in sample['gyro'])
            ax, ay, az = (float(v) * ACCEL_SCALE for v in sample['accel'])
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx, gy, gz
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az
            self.imu_pub.publish(msg)
        cloud = PointCloud2()
        # As the real driver stamps a frame: with its first point's time.
        first = int(points['timestamp'].min()) if len(points) else int(header['stamp_ns'])
        cloud.header.stamp = stamp_msg(first)
        cloud.header.frame_id = 'livox_frame'
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name='tag', offset=16, datatype=PointField.UINT8, count=1),
            PointField(name='line', offset=17, datatype=PointField.UINT8, count=1),
            PointField(name='timestamp', offset=18, datatype=PointField.FLOAT64, count=1)]
        cloud.is_bigendian = False
        cloud.point_step = POINT_DTYPE.itemsize
        cloud.row_step = POINT_DTYPE.itemsize * len(points)
        cloud.data = points.tobytes()
        cloud.is_dense = True
        self.cloud_pub.publish(cloud)
        self.bumper_pub.publish(Bool(data=bool(header['collided'])))

    def step(self) -> None:
        if self.finished:
            return
        if self.frame >= self.max_frames or self.done_seen:
            # finish() spins for the map_save reply, which a callback must not do: main() runs it.
            self.finished = True
            self.end_reason = 'exploration_done' if self.done_seen else 'budget'
            self.timer.cancel()
            return
        header, points, imu = self.env.step(self.v, self.w)
        self.publish_frame(header, points, imu)
        tx, ty, tyaw = header['truth']
        start = self.start
        c0, s0 = math.cos(start[2]), math.sin(start[2])
        dx, dy = tx - start[0], ty - start[1]
        truth = (c0 * dx + s0 * dy, -s0 * dx + c0 * dy, wrap(tyaw - start[2]))
        self.coverage.add((tx, ty, tyaw), points)
        self.truth_stamps.append((header['stamp_ns'] + int(FRAME_S * 1e9)) * 1e-9)
        self.truth_xy.append((truth[0], truth[1]))
        if self.prev_truth is not None:
            self.distance += math.hypot(tx - self.prev_truth[0], ty - self.prev_truth[1])
        self.prev_truth = (tx, ty)
        self.collisions += int(header['collided'])
        est = self.slam_pose()
        if est is not None:
            self.errors.append(math.hypot(est[0] - truth[0], est[1] - truth[1]))
        odom = self.slam_pose(('odom',)) if self.pose_frame == 'map' else None
        if odom is not None:
            self.odom_errors.append(math.hypot(odom[0] - truth[0], odom[1] - truth[1]))
            self.pose_frame = 'map'
        cov = self.coverage.fraction()
        if self.coverage_90 is None and cov >= 0.9:
            self.coverage_90 = (round(self.frame * FRAME_S, 1), round(self.distance, 2))
        e = est or (float('nan'),) * 3
        self.frames.write(
            f'{self.frame},{self.frame * FRAME_S:.1f},{truth[0]:.4f},{truth[1]:.4f},'
            f'{truth[2]:.5f},{e[0]:.4f},{e[1]:.4f},{e[2]:.5f},{self.v:.3f},{self.w:.3f},'
            f'{self.status},,{cov:.4f},{int(header["collided"])}\n')
        if self.frame % 50 == 0:
            self.snapshot(truth, est)
        if self.frame % 100 == 0:
            error = self.errors[-1] if self.errors else float('nan')
            self.get_logger().info(
                f't={self.frame * FRAME_S:.0f}s coverage {cov:.3f} distance '
                f'{self.distance:.0f} m error {error:.2f} m status {self.status}')
        self.frame += 1

    def finish(self) -> None:
        """Save the map, write metrics.json and stop the simulator (outside any callback)."""
        reason = self.end_reason or 'interrupted'
        self.v = self.w = 0.0
        self.frames.close()
        saved = False
        if self.map_save.wait_for_service(timeout_sec=5.0):
            future = self.map_save.call_async(Empty.Request())
            deadline = time.time() + 120.0
            while not future.done() and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.5)
            saved = future.done()
        tum = self.save_dir / 'trajectory_optimized.tum'
        deadline = time.time() + 60.0
        while saved and not tum.is_file() and time.time() < deadline:
            time.sleep(1.0)
        ate = final_map_ate(tum, self.truth_stamps, self.truth_xy)
        errors = np.asarray(self.errors) if self.errors else np.asarray([float('nan')])
        metrics = {
            'world': self.world_name, 'seed': self.seed, 'end': reason,
            'frames': self.frame, 'seconds': round(self.frame * FRAME_S, 1),
            'distance_m': round(self.distance, 2), 'coverage': round(self.coverage.fraction(), 4),
            'coverage_90_seconds_distance': self.coverage_90,
            'final_map_ate_rmse_m': ate['rmse_m'], 'final_map_ate_raw_rmse_m': ate['raw_rmse_m'],
            'final_map_poses': ate['poses'],
            'live_position_error_rmse_m': round(float(np.sqrt(np.nanmean(errors ** 2))), 4),
            'live_position_error_max_m': round(float(np.nanmax(errors)), 4),
            'live_pose_frame': self.pose_frame,
            'live_odometry_error_rmse_m': (
                round(float(np.sqrt(np.mean(np.asarray(self.odom_errors) ** 2))), 4)
                if self.odom_errors else None),
            'collisions': self.collisions, 'map_saved': saved,
        }
        try:
            np.savez_compressed(
                self.out / 'snapshots.npz',
                meta=np.asarray([[d['t'], d['x0'], d['y0'], d['res'], d['w'], d['h']]
                                 for d in self.snapshots]).reshape(-1, 6),
                **{f'cells{i}': d['cells'] for i, d in enumerate(self.snapshots)})
        except (OSError, ValueError) as error:
            self.get_logger().warning(f'no snapshots.npz: {error}')
        (self.out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n',
                                               encoding='utf-8')
        self.get_logger().info(f'run ended ({reason}): {json.dumps(metrics)}')
        self.env.close()


def main() -> int:
    rclpy.init()
    node = SimBridge()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.finish()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
