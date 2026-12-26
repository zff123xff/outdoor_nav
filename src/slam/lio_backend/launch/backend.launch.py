"""Start the backend against an already-published TF tree and FAST-LIO data."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _node(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not namespace:
        raise RuntimeError('robot_namespace must not be empty')
    defaults = {
        'map_frame': f'{namespace}/map',
        'odom_frame': f'{namespace}/odom',
        'base_frame': f'{namespace}/base_link',
        'imu_frame': f'{namespace}/imu_link',
        'lidar_frame': f'{namespace}/livox_frame',
    }
    values = {name: LaunchConfiguration(name).perform(context) or default
              for name, default in defaults.items()}
    backend_config = LaunchConfiguration('backend_config').perform(context)
    if not os.path.isfile(backend_config):
        raise RuntimeError(f'Backend configuration not found: {backend_config}')
    return [Node(
        package='lio_backend', executable='lio_backend_node', name='lio_backend',
        namespace=namespace, output='screen',
        parameters=[backend_config, {
            **values,
            'mode': LaunchConfiguration('mode'),
            'map_path': LaunchConfiguration('map_path'),
            'output_dir': LaunchConfiguration('output_dir'),
            'pcd_only': LaunchConfiguration('pcd_only'),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'imu_cloud_topic': LaunchConfiguration('imu_cloud_topic'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend_config', default_value=PathJoinSubstitution([
            FindPackageShare('lio_backend'), 'config', 'backend.yaml'])),
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('pcd_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_frame', default_value=''),
        DeclareLaunchArgument('odom_frame', default_value=''),
        DeclareLaunchArgument('base_frame', default_value=''),
        DeclareLaunchArgument('imu_frame', default_value=''),
        DeclareLaunchArgument('lidar_frame', default_value=''),
        DeclareLaunchArgument('odom_topic', default_value='Odometry'),
        DeclareLaunchArgument('imu_cloud_topic', default_value='cloud_registered_body'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_node),
    ])

