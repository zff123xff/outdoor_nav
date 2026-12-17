"""Persistent operator RPC and read/limited-control Foxglove bridge."""
import os
import re
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def compose(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', ns):
        raise ValueError('Invalid robot namespace')
    p = '^/' + re.escape(ns) + '/'
    names = ['map', 'odom', 'slam/occupancy_grid', 'slam/map_pose', 'map_to_odom',
             'backend_status', 'navigation/localization_ready', 'navigation/localization_status',
             'navigation/task_ownership', 'global_path', 'plan', 'teb_global_plan',
             'teb_local_plan', 'teb_candidate_plan', 'teb_markers', 'teb_poses',
             'teb_feedback', 'local_costmap/costmap', 'global_costmap/costmap',
             'cmd_vel', 'goal_pose', 'manager/status', 'manager/log', 'operator/live_cloud', 'operator/preview_cloud']
    settings = {k: LaunchConfiguration(k) for k in ('workspace', 'map_root', 'params_file')}
    settings.update({k: ParameterValue(LaunchConfiguration(k), value_type=bool)
                     for k in ('allow_control', 'allow_motion', 'allow_map_write')})
    return [
        Node(package='outdoor_operator', executable='robot_manager.py', namespace=ns,
             name='robot_manager', parameters=[settings], output='screen'),
        Node(package='outdoor_operator', executable='telemetry_bridge.py', namespace=ns,
             name='operator_telemetry', parameters=[{
                 'cloud_hz': ParameterValue(LaunchConfiguration('cloud_hz'), value_type=float),
                 'max_points': ParameterValue(LaunchConfiguration('max_points'), value_type=int),
             }], output='screen'),
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             output='screen', parameters=[{
                 'address': '127.0.0.1', 'port': 8765, 'tls': False,
                 'topic_whitelist': ['^/tf$', '^/tf_static$', '^/rosout$'] +
                                    [p + name + '$' for name in names],
                 'service_whitelist': [p + 'manager/(' +
                    'get_status|list_maps|start_mode|stop_mode|set_initial_pose|send_goal|send_gps_goal|'
                    'start_area_search|cancel_task|save_map|load_editable_map|save_editable_map|'
                    'load_road_network|save_road_network|preview_map)
                 'client_topic_whitelist': ['(?!)'], 'param_whitelist': ['(?!)'],
                 'capabilities': ['connectionGraph', 'services'],
             }])
    ]


def generate_launch_description():
    workspace = os.path.expanduser('~/ww/outdoor_nav_1111')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('workspace', default_value=workspace),
        DeclareLaunchArgument('map_root', default_value=os.path.join(workspace, 'map')),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('allow_control', default_value='false'),
        DeclareLaunchArgument('allow_motion', default_value='false'),
        DeclareLaunchArgument('allow_map_write', default_value='false'),
        DeclareLaunchArgument('cloud_hz', default_value='2.0'),
        DeclareLaunchArgument('max_points', default_value='10000'),
        OpaqueFunction(function=compose),
    ])
],
                 'client_topic_whitelist': ['(?!)'], 'param_whitelist': ['(?!)'],
                 'capabilities': ['connectionGraph', 'services'],
             }])
    ]


def generate_launch_description():
    workspace = os.path.expanduser('~/ww/outdoor_nav_1111')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('workspace', default_value=workspace),
        DeclareLaunchArgument('map_root', default_value=os.path.join(workspace, 'map')),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('allow_control', default_value='false'),
        DeclareLaunchArgument('allow_motion', default_value='false'),
        DeclareLaunchArgument('allow_map_write', default_value='false'),
        DeclareLaunchArgument('cloud_hz', default_value='2.0'),
        DeclareLaunchArgument('max_points', default_value='10000'),
        OpaqueFunction(function=compose),
    ])
