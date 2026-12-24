"""Coordination components for one selected LIO navigation mode."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ns = LaunchConfiguration('robot_namespace')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('nav_mode', default_value='lidar_mapping'),
        DeclareLaunchArgument('cloud_topic', default_value='livox/lidar'),
        DeclareLaunchArgument('use_task_coordinator', default_value='true'),
        DeclareLaunchArgument('require_task_lease', default_value='true'),
        DeclareLaunchArgument('require_localization_state', default_value='true'),
        DeclareLaunchArgument('require_gps_health', default_value='false'),
        DeclareLaunchArgument('require_origin_ready', default_value='false'),
        DeclareLaunchArgument('require_explicit_rearm', default_value='false'),
        Node(package='nav_coordination', executable='localization_readiness',
             namespace=ns, output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('nav_coordination'), 'config', 'gps_health.yaml']), {'require_localization_state': ParameterValue(
                 LaunchConfiguration('require_localization_state'), value_type=bool),
                 'cloud_topic': LaunchConfiguration('cloud_topic'),
                 'require_gps_health': ParameterValue(LaunchConfiguration('require_gps_health'), value_type=bool),
                 'require_origin_ready': ParameterValue(LaunchConfiguration('require_origin_ready'), value_type=bool),
                 'use_sim_time': sim_time}]),
        Node(package='nav_coordination', executable='task_coordinator_v2',
             namespace=ns, parameters=[{'nav_mode': LaunchConfiguration('nav_mode'),
                                        'use_sim_time': sim_time}],
             condition=IfCondition(LaunchConfiguration('use_task_coordinator')), output='screen'),
        Node(package='nav_coordination', executable='navigation_velocity_gate',
             namespace=ns, output='screen', parameters=[{'require_task_lease': ParameterValue(
                 LaunchConfiguration('require_task_lease'), value_type=bool),
                 'require_explicit_rearm': ParameterValue(LaunchConfiguration('require_explicit_rearm'), value_type=bool),
                 'use_sim_time': sim_time}]),
    ])
