r"""Closed-loop autonomous exploration over ROS 2 in the active SLAM simulator.

Starts, with simulated time:

- ``sim_bridge.py``: the simulated robot (Mid-360 cloud and IMU, /clock, /bumper; /cmd_vel in)
  and the run's metrics; the launch ends when it exits;
- RKO-LIO's online node and graph_based_slam, with the harness's parameter files
  (eval_config.yaml: the walking preset plus the translation-only blend, the walking backend,
  the loop degeneracy gate);
- lidarslam_active's exploration node (frontier_info, inflation 0.8 m as in the harness);
- the navigator (``navigator:=``): ``follower`` (default), ``path_follower.py``, pure pursuit on
  the explorer's path; or ``nav2``, Nav2's controller, planner, behaviour and BT navigator servers
  (``nav2_params.yaml``) driving to the explorer's ``/goal_pose``.

graph_based_slam broadcasts map -> odom (``publish_map_to_odom_tf``); lidarslam_active plans in
odom, where its coverage grid stays consistent.

ros2 here may run on another Python than rclpy's, so start it with the ROS one, e.g.::

  python3.12 /opt/ros/jazzy/bin/ros2 launch \\
      tools/rne_active_slam_env/ros2/closed_loop.launch.py out_dir:=/tmp/run
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
PYTHON = '/usr/bin/python3.12'
RKO_PARAM = os.path.join(ROOT, 'tools', 'rne_active_slam_env',
                         'rko_lio_mid360_walking_translation_prior.yaml')
GRAPH_PARAM = os.path.join(ROOT, 'ros', 'lidarslam', 'param', 'lidarslam_mid360_rko_graph_walking.yaml')
NAV2_PARAM = os.path.join(HERE, 'nav2_params.yaml')
EXPLORATION_PARAM = os.path.join(ROOT, 'ros', 'lidarslam_active', 'config', 'exploration.yaml')


def navigation_nodes():
    """Return Nav2's servers for nav2_params.yaml and their lifecycle manager."""
    servers = [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
               ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator')]
    nodes = [Node(package=package, executable=name, name=name, parameters=[NAV2_PARAM],
                  output='log') for package, name in servers]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', parameters=[NAV2_PARAM],
                      output='log'))
    return nodes


def nodes(context):
    """Return the nodes, with the launch arguments resolved."""
    out_dir = LaunchConfiguration('out_dir').perform(context)
    save_dir = os.path.join(out_dir, 'map')
    os.makedirs(save_dir, exist_ok=True)
    with open(RKO_PARAM, encoding='utf-8') as stream:
        rko = yaml.safe_load(stream)
    rko.update({
        'lidar_topic': '/livox/lidar', 'imu_topic': '/livox/imu', 'base_frame': 'livox_frame',
        'odom_frame': 'odom', 'imu_acceleration_unit': 'auto', 'use_sim_time': True,
        'publish_deskewed_scan': True, 'odom_topic': '/rko_lio/odometry',
        'deskewed_scan_topic': '/rko_lio/frame',
    })
    graph_overrides = {
        'use_sim_time': True, 'use_odom_input': True, 'global_frame_id': 'map',
        'map_save_dir': save_dir,
        'save_pose_graph_path': os.path.join(save_dir, 'pose_graph.g2o'),
        'save_map_path': os.path.join(save_dir, 'map.pcd'),
        'extrinsic_lidar2base_quat_xyzw_xyz':
            [float(v) for v in rko['extrinsic_lidar2base_quat_xyzw_xyz']],
        # eval_config.yaml: the loop degeneracy gate (roadmap "False loop edges in the tunnels")
        'loop_min_translation_information_ratio': 0.002,
        'publish_map_to_odom_tf': True,
    }
    navigator = LaunchConfiguration('navigator').perform(context)
    if navigator not in ('follower', 'nav2'):
        raise RuntimeError(f"navigator must be 'follower' or 'nav2', not {navigator!r}")
    bridge = ExecuteProcess(
        cmd=[PYTHON, os.path.join(HERE, 'sim_bridge.py'), '--ros-args',
             '-p', ['world:=', LaunchConfiguration('world')],
             '-p', ['seed:=', LaunchConfiguration('seed')],
             '-p', ['pilaster_spacing:=', LaunchConfiguration('pilaster_spacing')],
             '-p', ['max_seconds:=', LaunchConfiguration('max_seconds')],
             '-p', ['real_time_factor:=', LaunchConfiguration('real_time_factor')],
             '-p', f'out_dir:={out_dir}', '-p', f'save_dir:={save_dir}'],
        output='screen')
    return [
        bridge,
        Node(package='rko_lio', executable='online_node', name='rko_lio', parameters=[rko],
             output='log'),
        Node(package='graph_based_slam', executable='graph_based_slam_node',
             parameters=[GRAPH_PARAM, graph_overrides],
             remappings=[('odom_input', '/rko_lio/odometry'), ('cloud_input', '/rko_lio/frame')],
             output='log'),
        Node(package='lidarslam_active', executable='exploration_node', name='lidarslam_active',
             parameters=[EXPLORATION_PARAM, {
                 'use_sim_time': True, 'global_frame': 'odom', 'robot_frame': 'livox_frame',
                 'inflation_radius': 0.8}],
             remappings=[('cloud', '/rko_lio/frame')], output='screen'),
        *(navigation_nodes() if navigator == 'nav2' else [ExecuteProcess(
            cmd=[PYTHON, os.path.join(HERE, 'path_follower.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', ['speed:=', LaunchConfiguration('speed')]],
            output='log')]),
        RegisterEventHandler(OnProcessExit(target_action=bridge,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ]


def generate_launch_description():
    """Declare the run's arguments (defaults: the roadmap's demonstration run)."""
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='tunnel_loop'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('pilaster_spacing', default_value='30'),
        DeclareLaunchArgument('max_seconds', default_value='900.0'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('navigator', default_value='follower',
                              description="'follower' (pure pursuit) or 'nav2'"),
        DeclareLaunchArgument('out_dir', default_value='/tmp/active_slam_ros2'),
        OpaqueFunction(function=nodes),
    ])
