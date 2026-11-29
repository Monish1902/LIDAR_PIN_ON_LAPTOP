"""
Single launch file for the whole system.

Starts, in one command:
  1. RPLIDAR A1 driver           -> /scan            (frame: laser)
  2. RF2O laser odometry         -> /odom_rf2o + TF  odom -> laser
  3. SLAM Toolbox (online async) -> /map       + TF  map  -> odom
  4. LiDAR CSV recorder          -> ~/Documents/lidar_csv_data/   (optional)
  5. P1-P6 waypoint flag marker  -> /waypoint_markers
  6. RViz2 with the saved config  (optional)
  7. 2D map -> 3D walls          -> /map_3d, /map_3d_walls       (off by default)

Usage:
  ros2 launch lidar_slam_bringup system.launch.py
  ros2 launch lidar_slam_bringup system.launch.py min_distance:=0.3
  ros2 launch lidar_slam_bringup system.launch.py use_rviz:=false
  ros2 launch lidar_slam_bringup system.launch.py serial_port:=/dev/ttyUSB1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    rplidar_share = get_package_share_directory('rplidar_ros')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    bringup_share = get_package_share_directory('lidar_slam_bringup')

    slam_params = os.path.join(bringup_share, 'config', 'slam_lidar.yaml')
    rviz_config = os.path.join(bringup_share, 'rviz', 'slam_waypoints.rviz')

    # ------------------------------------------------------------------
    # Launch arguments (change them on the command line with name:=value)
    # ------------------------------------------------------------------
    serial_port = LaunchConfiguration('serial_port')
    use_rviz = LaunchConfiguration('use_rviz')
    record_csv = LaunchConfiguration('record_csv')
    show_3d_walls = LaunchConfiguration('show_3d_walls')
    sample_period = LaunchConfiguration('sample_period')
    min_distance = LaunchConfiguration('min_distance')
    max_points = LaunchConfiguration('max_points')

    declare_args = [
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='USB serial port of the RPLIDAR A1'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Open RViz2 with the saved configuration'),
        DeclareLaunchArgument(
            'record_csv', default_value='true',
            description='Record LiDAR data to ~/Documents/lidar_csv_data'),
        DeclareLaunchArgument(
            'show_3d_walls', default_value='false',
            description='Publish the yellow 3D walls (map_to_pointcloud)'),
        DeclareLaunchArgument(
            'sample_period', default_value='10.0',
            description='Seconds between waypoint checks'),
        DeclareLaunchArgument(
            'min_distance', default_value='0.5',
            description='Metres: closer than this = same spot (no new flag)'),
        DeclareLaunchArgument(
            'max_points', default_value='6',
            description='Maximum number of flags (P1..Pn)'),
    ]

    # 1. RPLIDAR A1
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rplidar_share, 'launch', 'rplidar_a1_launch.py')
        ),
        launch_arguments={'serial_port': serial_port}.items(),
    )

    # 2. RF2O laser odometry (INFO spam hidden; warnings/errors still shown)
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[
            {
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'base_frame_id': 'laser',
                'odom_frame_id': 'odom',
                'publish_tf': True,
                'init_pose_from_topic': '',
                'freq': 10.0,
            }
        ],
    )

    # 3. SLAM Toolbox
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch',
                         'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': 'false',
        }.items(),
    )

    # 4. CSV data recorder (optional)
    lidar_csv_recorder_node = Node(
        package='lidar_slam_bringup',
        executable='lidar_csv_recorder',
        name='lidar_csv_recorder',
        output='screen',
        condition=IfCondition(record_csv),
    )

    # 5. P1-P6 red flag waypoint marker
    waypoint_marker_node = Node(
        package='lidar_slam_bringup',
        executable='waypoint_marker',
        name='waypoint_marker',
        output='screen',
        parameters=[
            {
                'map_frame': 'map',
                'base_frame': 'laser',
                'sample_period': ParameterValue(sample_period,
                                                value_type=float),
                'min_distance': ParameterValue(min_distance,
                                               value_type=float),
                'max_points': ParameterValue(max_points, value_type=int),
                'marker_scale': 1.0,
                'label_height': 0.25,
            }
        ],
    )

    # 6. RViz2 (INFO spam hidden; warnings/errors still shown)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config, '--ros-args', '--log-level', 'warn'],
        condition=IfCondition(use_rviz),
    )

    # 7. 2D map -> 3D walls (yellow). Off by default.
    map_to_pointcloud_node = Node(
        package='lidar_slam_bringup',
        executable='map_to_pointcloud',
        name='map_to_pointcloud',
        output='screen',
        condition=IfCondition(show_3d_walls),
    )

    return LaunchDescription(declare_args + [
        rplidar_launch,
        rf2o_node,
        slam_launch,
        lidar_csv_recorder_node,
        waypoint_marker_node,
        rviz_node,
        map_to_pointcloud_node,
    ])
