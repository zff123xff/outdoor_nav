"""Standalone FAST-LIO backend. A higher-level mode launch may include this."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('odom_frame', default_value='camera_init'),
        DeclareLaunchArgument('odom_topic', default_value='Odometry'),
        DeclareLaunchArgument('body_cloud_topic', default_value='cloud_registered_body'),
    ]
    args.append(Node(
        package='lio_backend', executable='lio_backend_node', name='lio_backend',
        namespace=LaunchConfiguration('robot_namespace'), output='screen',
        parameters=[{key: LaunchConfiguration(key) for key in (
            'mode', 'map_path', 'output_dir', 'map_frame', 'odom_frame',
            'odom_topic', 'body_cloud_topic')}],
    ))
    return LaunchDescription(args)
