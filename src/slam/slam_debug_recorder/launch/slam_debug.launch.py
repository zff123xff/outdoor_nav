"""Minimal SLAM debug launch (Task 8).

Starts only the LiDAR/SLAM chain needed to record usable debug data:

    livox_ros_driver2  ->  fast_lio mapping  (+ optional RViz /
                                               slam_debug_recorder)

It deliberately does NOT start Nav2, controllers, planners, the task pipeline
or any other perception node. `scripts/debug_record.sh` starts this launch and
owns the rosbag + CSV lifecycle.

Example:
    ros2 launch slam_debug_recorder slam_debug.launch.py \
        robot_namespace:=robot_1 \
        lio_config:=/path/to/mid360.yaml \
        params_file:=/path/to/go2w_nav2.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from robot_launch.bringup.tf_extrinsics import read_mounts


def _fast_lio_node(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    params_file = LaunchConfiguration('params_file').perform(context)
    mounts = read_mounts(params_file, namespace)
    return [Node(
        package='fast_lio', executable='fastlio_mapping', name='fast_lio',
        namespace=namespace, output='screen', arguments=['--ros-args', '--disable-stdout-logs'],
        parameters=[
            LaunchConfiguration('lio_config').perform(context),
            LaunchConfiguration('fusion_config').perform(context),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'common.odom_frame': LaunchConfiguration('odom_frame'),
                'common.body_frame': LaunchConfiguration('imu_frame'),
                'common.lid_topic': 'livox/lidar',
                'common.imu_topic': 'livox/imu',
                'mapping.extrinsic_est_en': False,
                'mapping.extrinsic_T': mounts['fastlio_extrinsic_T'],
                'mapping.extrinsic_R': mounts['fastlio_extrinsic_R'],
                'pcd_save.pcd_save_en': False,
                'publish_debug_info': ParameterValue(
                    LaunchConfiguration('publish_debug_info'), value_type=bool),
            },
        ])]


def _validate_inputs(context):
    lio_config = LaunchConfiguration('lio_config').perform(context).strip()
    if not os.path.isfile(lio_config):
        raise RuntimeError('lio_config does not exist: ' + lio_config)
    fusion_config = LaunchConfiguration('fusion_config').perform(context).strip()
    if not os.path.isfile(fusion_config):
        raise RuntimeError('fusion_config does not exist: ' + fusion_config)
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    if params_file and not os.path.isfile(params_file):
        raise RuntimeError('params_file does not exist: ' + params_file)
    if LaunchConfiguration('use_mid360').perform(context).lower() == 'true':
        mid360_config = LaunchConfiguration('mid360_config').perform(context).strip()
        if not os.path.isfile(mid360_config):
            raise RuntimeError('mid360_config does not exist: ' + mid360_config)
    if LaunchConfiguration('start_recorder').perform(context).lower() == 'true':
        output_dir = LaunchConfiguration('recorder_output_dir').perform(context).strip()
        if not output_dir:
            raise RuntimeError('start_recorder:=true requires recorder_output_dir:=/path/to/csv')
    return []


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')
    recorder_share = get_package_share_directory('slam_debug_recorder')

    namespace = LaunchConfiguration('robot_namespace')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    use_mid360 = LaunchConfiguration('use_mid360')

    mid360_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        namespace=namespace,
        output='screen',
        parameters=[{
            'xfer_format': 0,
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': [namespace, TextSubstitution(text='/livox_frame')],
            'imu_frame_id': [namespace, TextSubstitution(text='/imu_link')],
            'lvx_file_path': '/home/livox/livox_test.lvx',
            'user_config_path': LaunchConfiguration('mid360_config'),
            'cmdline_input_bd_code': 'livox0000000001',
        }],
        condition=IfCondition(use_mid360),
    )

    fast_lio_node = OpaqueFunction(function=_fast_lio_node)

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=namespace,
        output='screen',
        # Relative display topics resolve under the robot namespace. The fixed
        # frame must be the namespaced odom frame (odom_frame arg).
        arguments=['-d', LaunchConfiguration('rviz_config'),
                   '-f', LaunchConfiguration('odom_frame')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    recorder_node = Node(
        package='slam_debug_recorder',
        executable='slam_debug_recorder',
        name='slam_debug_recorder',
        output='screen',
        parameters=[
            os.path.join(recorder_share, 'config', 'slam_debug.yaml'),
            {
                'output_dir': LaunchConfiguration('recorder_output_dir'),
                'use_sim_time': use_sim_time,
            },
        ],
        condition=IfCondition(LaunchConfiguration('start_recorder')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'lio_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('fast_lio'), 'config', 'mid360.yaml']),
            description='FAST-LIO YAML actually loaded by the mapping node.'),
        DeclareLaunchArgument(
            'fusion_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('fast_lio'), 'config', 'fusion.yaml']),
            description='Degeneracy/ZUPT/SportModeState parameter YAML loaded '
                        'after lio_config (e.g. fusion_test.yaml for bench runs).'),
        DeclareLaunchArgument('publish_debug_info', default_value='true',
                              description='Enable /lio_debug_info (Task 4 publisher).'),
        DeclareLaunchArgument('odom_frame', default_value=[namespace, '/odom']),
        DeclareLaunchArgument('imu_frame', default_value=[namespace, '/imu_link']),
        DeclareLaunchArgument('use_mid360', default_value='true'),
        DeclareLaunchArgument(
            'mid360_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('livox_ros_driver2'), 'config', 'MID360_config.json'])),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(
                get_package_share_directory('robot_launch'), 'config', 'go2w_nav2.yaml'),
            description='Single physical sensor-mount configuration shared with the main bringup.'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(recorder_share, 'rviz', 'pose_debug.rviz'),
            description='RViz config for the debug pose view (TF, Odometry, '
                        'path, registered cloud).'),
        DeclareLaunchArgument(
            'start_recorder', default_value='false',
            description='Start slam_debug_recorder too (debug_record.sh does '
                        'this as a separate step to control stop order).'),
        DeclareLaunchArgument('recorder_output_dir', default_value=''),
        OpaqueFunction(function=_validate_inputs),
        mid360_driver,
        fast_lio_node,
        rviz_node,
        recorder_node,
    ])
