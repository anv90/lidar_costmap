"""Real LiDAR: sllidar_ros2 A1 driver + static TFs + Nav2 local costmap + lifecycle manager.

TF tree: odom -> base_link -> laser. Driver publishes /scan with frame_id laser.
Output: /local_costmap/costmap (nav_msgs/OccupancyGrid).

Launch args:
  serial_port                          LiDAR USB port (default /dev/ttyUSB0)
  laser_x, laser_y, laser_z, laser_yaw laser pose in base_link [m, rad]
                                       TBD: measured after mounting (PLAN.md Phase 8)
  use_fake_odom                        publish identity odom -> base_link (default true)
  use_rviz                             start rviz2 with fixed frame odom (default false)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('lidar_costmap'), 'config', 'local_costmap_params.yaml')
    driver_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'), 'launch', 'sllidar_a1_launch.py')

    serial_port = LaunchConfiguration('serial_port')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')
    use_fake_odom = LaunchConfiguration('use_fake_odom')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Serial port of the RPLIDAR A1'),
        # TBD: laser_x/y/z/yaw are bench placeholders, measured after mounting.
        DeclareLaunchArgument(
            'laser_x', default_value='0.0',
            description='Laser x in base_link [m] (TBD: measured after mounting)'),
        DeclareLaunchArgument(
            'laser_y', default_value='0.0',
            description='Laser y in base_link [m] (TBD: measured after mounting)'),
        DeclareLaunchArgument(
            'laser_z', default_value='0.10',
            description='Laser z in base_link [m] (TBD: measured after mounting)'),
        DeclareLaunchArgument(
            'laser_yaw', default_value='0.0',
            description='Laser yaw in base_link [rad], CCW positive; 3.14159 if the scan '
                        'is reversed (TBD: set from the Phase 6 box check)'),
        DeclareLaunchArgument(
            'use_fake_odom', default_value='true',
            description='Publish identity odom -> base_link (set false once odometry runs)'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Start rviz2 (fixed frame odom)'),

        # Vendor driver, configured only through its launch arguments.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver_launch),
            launch_arguments={'serial_port': serial_port, 'frame_id': 'laser'}.items()),

        # odom -> base_link: identity placeholder until the odometry block publishes it.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='odom_to_base_link',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                       '--frame-id', 'odom', '--child-frame-id', 'base_link'],
            condition=IfCondition(use_fake_odom)),

        # base_link -> laser: mounting pose (LiDAR mounted level, so roll = pitch = 0).
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['--x', laser_x, '--y', laser_y, '--z', laser_z,
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', laser_yaw,
                       '--frame-id', 'base_link', '--child-frame-id', 'laser']),

        # Same costmap + lifecycle manager as sim_testbench.launch.py.
        Node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d',
            name='local_costmap', namespace='local_costmap',
            parameters=[params_file],
            output='screen'),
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
