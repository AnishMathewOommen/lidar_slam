#!/usr/bin/env python3
"""Pure-pursuit path follower for the ROS 2 closed loop (the harness's controller).

Follows ``exploration_path`` (``nav_msgs/Path`` from lidarslam_active, in its global frame) with
the robot pose from TF (path frame <- ``robot_frame``) and publishes ``/cmd_vel``. On
``/bumper`` it backs away for 0.8 s, then follows the path again; it stops when the path is
reached or when lidarslam_active reports the exploration done. It stands still until the SLAM's
TF exists. A stand-in for a navigation stack (Nav2 is not used here).

  python3.12 path_follower.py --ros-args -p speed:=1.0
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as PathMsg
from std_msgs.msg import Bool, String
import tf2_ros

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from run_closed_loop import pure_pursuit, yaw_of  # noqa: E402  (the harness, one directory up)


class PathFollower(Node):
    """exploration_path + TF -> cmd_vel."""

    def __init__(self):
        super().__init__('path_follower')
        self.robot_frame = self.declare_parameter('robot_frame', 'livox_frame').value
        self.speed = float(self.declare_parameter('speed', 1.0).value)
        self.reached_distance = float(self.declare_parameter('reached_distance', 0.6).value)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PathMsg, 'exploration_path', self.on_path, 10)
        self.create_subscription(Bool, '/bumper', self.on_bumper, 10)
        self.create_subscription(String, 'exploration_status', self.on_status, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.path: list[tuple[float, float]] = []
        self.path_frame = 'odom'
        self.back_off_ticks = 0
        self.done = False
        self.create_timer(0.1, self.control)

    def on_path(self, msg: PathMsg) -> None:
        self.path_frame = msg.header.frame_id or self.path_frame
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_bumper(self, msg: Bool) -> None:
        if msg.data:
            self.back_off_ticks = 8

    def on_status(self, msg: String) -> None:
        self.done = msg.data in ('exploration_done', 'no_reachable_goal')

    def control(self) -> None:
        cmd = Twist()
        if self.back_off_ticks > 0:
            self.back_off_ticks -= 1
            cmd.linear.x = -0.3
        elif not self.done and len(self.path) > 1:
            try:
                t = self.tf_buffer.lookup_transform(self.path_frame, self.robot_frame,
                                                    rclpy.time.Time())
            except tf2_ros.TransformException:
                t = None
            if t is not None:
                q = t.transform.rotation
                pose = (t.transform.translation.x, t.transform.translation.y,
                        yaw_of([q.x, q.y, q.z, q.w]))
                end = self.path[-1]
                if math.hypot(end[0] - pose[0], end[1] - pose[1]) > self.reached_distance:
                    v, w, _ = pure_pursuit(pose, self.path, speed=self.speed)
                    cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)


def main() -> int:
    rclpy.init()
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
