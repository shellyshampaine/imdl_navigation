"""Localization in a saved map: like mapping.launch.py, but the map is loaded and stays fixed.

Poses in frame "map" therefore mean the same place in every run. Obstacles that are not in the
saved map only appear in the Nav2 costmaps, never in /map.

Put the robot at the map origin, where mapping was started, facing the same way. Otherwise pass
its pose: the heading must be right within 30 deg, the position is corrected from the lidar.

TF topics are the same as in mapping.launch.py. Do not run both launch files together.

Usage:
  ros2 launch navigation localization.launch.py
  ros2 launch navigation localization.launch.py map:=lab_finished
  ros2 launch navigation localization.launch.py map:=/absolute/path/other.pbstream
  ros2 launch navigation localization.launch.py initial_x:=0.4 initial_y:=0.3 initial_yaw:=1.57
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('navigation')
    config_dir = os.path.join(share, 'config')
    map_arg = LaunchConfiguration('map')
    # "lab" -> <share>/maps/lab.pbstream; a path ending in .pbstream is used as it is
    map_file = PythonExpression([
        "'", map_arg, "' if '", map_arg, "'.endswith('.pbstream') else '",
        os.path.join(share, 'maps'), "/", map_arg, ".pbstream'"])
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
        DeclareLaunchArgument('map', default_value='lab_finished',
                              description='Name of a map in navigation/maps, or a path to a .pbstream'),
        DeclareLaunchArgument('initial_x', default_value='0.0',
                              description='Robot x in the saved map at start in metres'),
        DeclareLaunchArgument('initial_y', default_value='0.0',
                              description='Robot y in the saved map at start in metres'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='Robot heading in the saved map at start in radians'),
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

            # 4) Cartographer, saved map loaded frozen -> map -> odom
            Node(
                package='cartographer_ros',
                executable='cartographer_node',
                name='cartographer_node',
                output='screen',
                parameters=[{'use_sim_time': False}],
                arguments=['-configuration_directory', config_dir,
                           '-configuration_basename', 'localization.lua',
                           '-load_state_filename', map_file,
                           '-start_trajectory_with_default_topics=false'],
                remappings=[('odom', odom_topic),  # explicit, in case SetRemap is missed
                            ('scan', '/scan_filtered')],
            ),

            # 5) Start localizing at the given pose (exits when done)
            Node(
                package='navigation',
                executable='start_localization',
                name='start_localization',
                output='screen',
                parameters=[{
                    'configuration_directory': config_dir,
                    'configuration_basename': 'localization.lua',
                    'initial_x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
                    'initial_y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
                    'initial_yaw': ParameterValue(LaunchConfiguration('initial_yaw'), value_type=float),
                }],
            ),

            # 6) Saved map only -> /map occupancy grid (new obstacles stay out of it)
            Node(
                package='cartographer_ros',
                executable='cartographer_occupancy_grid_node',
                name='occupancy_grid_node',
                output='screen',
                parameters=[{'use_sim_time': False}],
                arguments=['-resolution', '0.02', '-publish_period_sec', '1.0',
                           '-include_unfrozen_submaps=false'],
            ),

            # 7) Nav2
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