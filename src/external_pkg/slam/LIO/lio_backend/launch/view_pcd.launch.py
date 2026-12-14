"""View a saved PCD without starting navigation or hardware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    frame = LaunchConfiguration('frame_id')
    return LaunchDescription([
        DeclareLaunchArgument('pcd_path', description='Absolute path to the saved PCD.'),
        DeclareLaunchArgument('frame_id', default_value='robot_1/map'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        Node(package='lio_backend', executable='pcd_map_publisher', output='screen',
             parameters=[{'pcd_path': LaunchConfiguration('pcd_path'), 'frame_id': frame}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([
                 FindPackageShare('lio_backend'), 'rviz', 'pcd.rviz']), '-f', frame]),
    ])
