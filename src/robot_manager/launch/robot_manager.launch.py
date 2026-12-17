"""Start hardware once plus the always-on robot manager and Foxglove bridge."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from robot_launch.bringup import mavros
from robot_launch.bringup.source import ComponentSource


def generate_launch_description():
    ns = LaunchConfiguration('robot_namespace')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('use_go2w_driver', default_value='true'),
        DeclareLaunchArgument('use_mid360', default_value='true'),
        DeclareLaunchArgument('use_foxglove', default_value='true'),
        DeclareLaunchArgument('use_mavros', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('fcu_url', default_value='/dev/ttyACM0:230400'),
        DeclareLaunchArgument('foxglove_address', default_value='0.0.0.0'),
        DeclareLaunchArgument('navigation_params_file', default_value=''),
        IncludeLaunchDescription(
            ComponentSource(mavros.generate_launch_description),
            launch_arguments={'robot_namespace': ns, 'fcu_url': LaunchConfiguration('fcu_url')}.items(),
            condition=IfCondition(LaunchConfiguration('use_mavros'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('go2w_driver'), 'launch', 'go2w_driver.launch.py'])),
            launch_arguments={'robot_namespace': ns}.items(),
            condition=IfCondition(LaunchConfiguration('use_go2w_driver'))),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', namespace=ns, output='screen',
             parameters=[{
                 'xfer_format': 0, 'multi_topic': 0, 'data_src': 0,
                 'publish_freq': 10.0, 'output_data_type': 0,
                 'frame_id': [ns, TextSubstitution(text='/livox_frame')],
                 'lvx_file_path': '/home/livox/livox_test.lvx',
                 'user_config_path': PathJoinSubstitution([
                     FindPackageShare('livox_ros_driver2'), 'config', 'MID360_config.json']),
                 'cmdline_input_bd_code': 'livox0000000001',
             }], condition=IfCondition(LaunchConfiguration('use_mid360'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_manager'), 'launch', 'robot_manager.launch.py'])),
            launch_arguments={
                'robot_namespace': ns,
                'use_foxglove': LaunchConfiguration('use_foxglove'),
                'navigation_params_file': LaunchConfiguration('navigation_params_file'),
                'foxglove_address': LaunchConfiguration('foxglove_address'),
            }.items()),
    ])
