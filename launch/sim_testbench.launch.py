"""Simulation testbench: static TFs + Nav2 local costmap + lifecycle manager (no LiDAR driver).

TF tree: odom -> base_link -> laser. A fake /scan comes from `ros2 run lidar_costmap test_script`.
Output: /local_costmap/costmap (nav_msgs/OccupancyGrid).

Launch args:
  laser_yaw  yaw of the laser in base_link, radians (default 0.0)
  use_rviz   start rviz2 with fixed frame odom (default false)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('lidar_costmap'), 'config', 'local_costmap_params.yaml')

    laser_yaw = LaunchConfiguration('laser_yaw')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'laser_yaw', default_value='0.0',
            description='Yaw of laser in base_link [rad], CCW positive (REP 103)'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Start rviz2 (fixed frame odom)'),

        # odom -> base_link: identity placeholder until the odometry block publishes it.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='odom_to_base_link',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                       '--frame-id', 'odom', '--child-frame-id', 'base_link']),

        # base_link -> laser: bench placeholder, laser 0.10 m above base_link.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.10',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', laser_yaw,
                       '--frame-id', 'base_link', '--child-frame-id', 'laser']),

        # Nav2 costmap: node /local_costmap/local_costmap -> topic /local_costmap/costmap.
        Node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d',
            name='local_costmap', namespace='local_costmap',
            parameters=[params_file],
            output='screen'),

        # Configures and activates the costmap (it is a lifecycle node).
        # Same namespace as the costmap so the bond and service names match.
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_costmap', namespace='local_costmap',
            # bond_timeout 0.0 disables the bond check: the standalone nav2_costmap_2d node
            # never creates a bond, so with bonding on the manager reports "unable to be
            # reached ... by bond" and aborts bringup (checked with ros2 topic info -v).
            parameters=[{'autostart': True, 'node_names': ['local_costmap'],
                         'bond_timeout': 0.0}],
            output='screen'),

        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-f', 'odom'],
            condition=IfCondition(use_rviz)),
    ])
