"""Handheld mapping: RPLidar C1 + static TF + odom->TF + Cartographer + Nav2.

TF: every node here reads and writes the Jetson's own TF topics (default
/group_4/tf_local and /group_4/tf_local_static). The robot keeps publishing its
TF on /group_4/tf, but nothing here listens to it, because it arrives corrupted
over Wi-Fi. odom -> base_link comes from odom_to_tf instead, built from the
robot's odometry. Other tools (RViz, operation_tree) must use the same topics:
  rviz2 --ros-args -r /tf:=/group_4/tf_local -r /tf_static:=/group_4/tf_local_static

Usage:
  ros2 launch navigation mapping.launch.py
  ros2 launch navigation mapping.launch.py serial_port:=/dev/ttyUSB1
  ros2 launch navigation mapping.launch.py odom_topic:=/group_4/odom
  ros2 launch navigation mapping.launch.py cmd_vel_topic:=/group_4/cmd_vel
  ros2 launch navigation mapping.launch.py tf_topic:=/tf tf_static_topic:=/tf_static
  ros2 launch navigation mapping.launch.py laser_z:=0.12           # lidar height above base_link (m)
  ros2 launch navigation mapping.launch.py laser_yaw:=0.0          # lidar rotation about z (rad)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('navigation'), 'config')
    serial_port = LaunchConfiguration('serial_port')
    odom_topic = LaunchConfiguration('odom_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    tf_topic = LaunchConfiguration('tf_topic')
    tf_static_topic = LaunchConfiguration('tf_static_topic')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0',
                              description='USB port of the RPLidar C1'),
        DeclareLaunchArgument('odom_topic', default_value='/group_4/odom',
                              description='Topic the robot publishes nav_msgs/Odometry on'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/group_4/cmd_vel',
                              description='Topic the robot takes geometry_msgs/Twist on'),
        DeclareLaunchArgument('tf_topic', default_value='/group_4/tf_local',
                              description='TF topic used by every node in this launch. '
                                          'Keep it different from the robot\'s /group_4/tf'),
        DeclareLaunchArgument('tf_static_topic', default_value='/group_4/tf_local_static',
                              description='Static TF topic used by every node in this launch'),
        # Lidar position relative to the robot's turning centre, measured by hand. Scan matching vs
        # wheel odometry gave y = 0.045 instead. If it is wrong, turning on the spot looks like a
        # circle, and the robot never settles on a goal.
        DeclareLaunchArgument('laser_x', default_value='0.1475',
                              description='Lidar offset forward of base_link in metres'),
        DeclareLaunchArgument('laser_y', default_value='0.066',
                              description='Lidar offset left of base_link in metres'),
        # Must be above 0: the local costmap's voxel grid starts at z=0, so a
        # laser at z=0 falls outside it and obstacles are never cleared.
        DeclareLaunchArgument('laser_z', default_value='0.1',
                              description='Height of the lidar above base_link in metres'),
        # Default is 180 deg: with yaw 0, Cartographer saw forward driving as
        # reversing, while rotation still looked right.
        DeclareLaunchArgument('laser_yaw', default_value='3.14159',
                              description='Yaw of the laser frame relative to base_link in radians'),

        # Everything inside this group gets the remaps below, including the
        # nodes started by the included Slamtec and Nav2 launch files.
        GroupAction([
            # /odom -> /group_4/odom for Cartographer and Nav2 (bt_navigator,
            # velocity_smoother, controller etc. all subscribe to "odom")
            SetRemap(src='/odom', dst=odom_topic),

            # Send only Nav2's two final outputs to the robot. A plain /cmd_vel
            # remap would also catch the controller and the smoother's input,
            # bypassing the velocity smoother (first matching remap wins).
            SetRemap(src='/cmd_vel_smoothed', dst=cmd_vel_topic),  # path following
            SetRemap(src='behavior_server:/cmd_vel', dst=cmd_vel_topic),  # spin, backup

            # The Jetson's own TF tree, separate from the robot's /group_4/tf
            SetRemap(src='/tf', dst=tf_topic),
            SetRemap(src='/tf_static', dst=tf_static_topic),

            # 1) RPLidar C1 driver -> /scan in frame "laser"
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('sllidar_ros2'), 'launch', 'sllidar_c1_launch.py')),
                launch_arguments={
                    'serial_port': serial_port,
                    'frame_id': 'laser',
                }.items(),
            ),

            # 2) base_link -> laser
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='base_to_laser',
                arguments=['--x', laser_x, '--y', laser_y, '--z', laser_z,
                           '--roll', '0', '--pitch', '0', '--yaw', laser_yaw,
                           '--frame-id', 'base_link', '--child-frame-id', 'laser'],
            ),

            # 2b) /scan -> /scan_filtered without the robot's own body and arm. Sector measured with
            # the arm in its driving position; measure again if the arm is carried differently.
            Node(
                package='navigation',
                executable='scan_self_filter',
                name='scan_self_filter',
                output='screen',
                parameters=[{
                    'angle_from': -184.0,
                    'angle_to': -96.0,
                    'max_range': 0.35,
                    'laser_yaw': ParameterValue(laser_yaw, value_type=float),
                }],
                remappings=[('scan', '/scan'), ('scan_filtered', '/scan_filtered')],
            ),

            # 3) odom -> base_link from the robot's odometry (replaces the robot's own TF)
            Node(
                package='navigation',
                executable='odom_to_tf',
                name='odom_to_tf',
                output='screen',
                parameters=[{'publish_2d': True}],
                remappings=[('odom', odom_topic)],
            ),

            # 4) Cartographer SLAM -> map -> odom (uses /scan and the remapped odom topic)
            Node(
                package='cartographer_ros',
                executable='cartographer_node',
                name='cartographer_node',
                output='screen',
                parameters=[{'use_sim_time': False}],
                arguments=['-configuration_directory', config_dir,
                           '-configuration_basename', 'navigation.lua'],
                remappings=[('odom', odom_topic),  # explicit, in case SetRemap is missed
                            ('scan', '/scan_filtered')],
            ),

            # 5) Submaps -> /map occupancy grid
            Node(
                package='cartographer_ros',
                executable='cartographer_occupancy_grid_node',
                name='occupancy_grid_node',
                output='screen',
                parameters=[{'use_sim_time': False}],
                arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
            ),

            # 6) Nav2
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': 'false',
                    'params_file': os.path.join(config_dir, 'nav2_params.yaml'),
                }.items(),
            ),

            
        ]),
    ])