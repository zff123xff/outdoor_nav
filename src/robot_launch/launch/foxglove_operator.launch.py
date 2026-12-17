"""Independent, loopback-only Foxglove bridge. Start once; navigation uses use_foxglove:=false."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import re

def compose(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', ns):
        raise ValueError('Invalid robot namespace')
    prefix = '^/' + re.escape(ns) + '/'
    topics = ['map', 'odom', 'slam/occupancy_grid', 'slam/map_pose',
              'map_to_odom', 'backend_status', 'global_path', 'plan',
              'teb_global_plan', 'teb_local_plan', 'teb_candidate_plan',
              'teb_markers', 'teb_poses', 'teb_feedback',
              'local_costmap/costmap', 'global_costmap/costmap',
              'cmd_vel', 'goal_pose', 'operator/status', 'operator/preview_cloud',
              'operator/live_cloud']
    return [Node(package='foxglove_bridge', executable='foxglove_bridge',
                 name='foxglove_bridge', output='screen', parameters=[{
                     'address': '127.0.0.1', 'port': 8765, 'tls': False,
                     'topic_whitelist': ['^/tf$', '^/tf_static$', '^/rosout$'] +
                                        [prefix + name + '$' for name in topics],
                     'service_whitelist': ['(?!)'],
                     'client_topic_whitelist': ['(?!)'],
                     'param_whitelist': ['(?!)'],
                     'capabilities': ['connectionGraph'],
                 }])]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        OpaqueFunction(function=compose),
    ])
