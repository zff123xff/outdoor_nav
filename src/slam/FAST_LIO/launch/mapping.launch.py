"""Start FAST-LIO with the workspace's shared sensor calibration."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from robot_launch.bringup.tf_extrinsics import read_mounts


def _nodes(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not namespace:
        raise RuntimeError('robot_namespace must not be empty')
    params_file = LaunchConfiguration('params_file').perform(context)
    mounts = read_mounts(params_file, namespace)
    odom_frame = LaunchConfiguration('odom_frame').perform(context) or namespace + '/odom'
    imu_frame = LaunchConfiguration('imu_frame').perform(context) or namespace + '/imu_link'
    config = PathJoinSubstitution([
        LaunchConfiguration('config_path'), LaunchConfiguration('config_file')])
    return [Node(
        package='fast_lio', executable='fastlio_mapping', namespace=namespace,
        name='fast_lio', output='screen',
        parameters=[config, {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'common.odom_frame': odom_frame,
            'common.body_frame': imu_frame,
            'common.lid_topic': 'livox/lidar',
            'common.imu_topic': 'livox/imu',
            'mapping.extrinsic_est_en': False,
            'mapping.extrinsic_T': mounts['fastlio_extrinsic_T'],
            'mapping.extrinsic_R': mounts['fastlio_extrinsic_R'],
            'initialization.base_imu_T': mounts['base_imu_T'],
            'initialization.base_imu_R': mounts['base_imu_R'],
            'pcd_save.pcd_save_en': False,
        }]), Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_cfg')],
            remappings=[('/cloud_registered', '/' + namespace + '/cloud_registered')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        )]


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')
    robot_launch_share = get_package_share_directory('robot_launch')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            robot_launch_share, 'config', 'go2w_nav2.yaml')),
        DeclareLaunchArgument('odom_frame', default_value=''),
        DeclareLaunchArgument('imu_frame', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('config_path', default_value=os.path.join(
            fast_lio_share, 'config')),
        DeclareLaunchArgument('config_file', default_value='mid360.yaml'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_cfg', default_value=os.path.join(
            fast_lio_share, 'rviz', 'fastlio.rviz')),
        OpaqueFunction(function=_nodes),
    ])
