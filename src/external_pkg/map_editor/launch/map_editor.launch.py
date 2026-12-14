from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('map_topic', default_value='slam/occupancy_grid'),
        DeclareLaunchArgument('static_map_topic', default_value='map'),
        DeclareLaunchArgument('pose_topic', default_value='slam/map_pose'),
        DeclareLaunchArgument('simulation_mode', default_value='false'),
        DeclareLaunchArgument('diagnostics_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('navigation_params_file', default_value=''),
        Node(
            package='map_editor',
            executable='map_edit',
            name='map_editor',
            namespace=LaunchConfiguration('robot_namespace'),
            output='screen',
            parameters=[{
                'map_topic': LaunchConfiguration('map_topic'),
                'static_map_topic': LaunchConfiguration('static_map_topic'),
                'pose_topic': LaunchConfiguration('pose_topic'),
                'simulation_mode': ParameterValue(LaunchConfiguration('simulation_mode'), value_type=bool),
                'diagnostics_enabled': ParameterValue(
                    LaunchConfiguration('diagnostics_enabled'), value_type=bool),
                'navigation_params_file': LaunchConfiguration('navigation_params_file'),
            }],
        ),
    ])
