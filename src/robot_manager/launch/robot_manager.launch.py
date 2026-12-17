"""Always-on robot manager, rate-limited telemetry and Foxglove WebSocket bridge."""
import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('robot_namespace')
    project_root = LaunchConfiguration('project_root')
    params_file = LaunchConfiguration('navigation_params_file')
    use_foxglove = LaunchConfiguration('use_foxglove')

    def ns_pattern(suffix):
        return [TextSubstitution(text='^/'), namespace, TextSubstitution(text=suffix + '$')]

    topic_whitelist = [
        '^/tf$', '^/tf_static$', '^/rosout$',
        ns_pattern('/tf'), ns_pattern('/tf_static'),
        ns_pattern('/map'), ns_pattern('/slam/occupancy_grid'), ns_pattern('/slam/map_pose'),
        ns_pattern('/backend_status'), ns_pattern('/manager/status'), ns_pattern('/manager/log'),
        ns_pattern('/odom'), ns_pattern('/Odometry'), ns_pattern('/cmd_vel'),
        ns_pattern('/cmd_vel_nav'), ns_pattern('/cmd_vel_nav_raw'), ns_pattern('/cmd_vel_remote'),
        '^/diagnostics
        ns_pattern('/telemetry/pcd_map'), ns_pattern('/telemetry/map'), ns_pattern('/telemetry/lidar'), ns_pattern('/telemetry/odom'),
        ns_pattern('/telemetry/local_costmap'), ns_pattern('/telemetry/global_costmap'),
        ns_pattern('/telemetry/teb_local_plan'), ns_pattern('/telemetry/teb_global_plan'),
        ns_pattern('/telemetry/teb_candidate_plan'), ns_pattern('/telemetry/teb_markers'),
        ns_pattern('/teb_feedback'), ns_pattern('/teb_poses'), ns_pattern('/teb_local_plan'),
        ns_pattern('/teb_global_plan'), ns_pattern('/teb_candidate_plan'), ns_pattern('/teb_markers'),
        ns_pattern('/global_path'), ns_pattern('/global_plan'), ns_pattern('/received_global_plan'),
        ns_pattern('/local_costmap/costmap'), ns_pattern('/global_costmap/costmap'), ns_pattern('/goal_pose'),
    ]
    manager_services = (
        'get_status|list_maps|start_mode|stop_mode|set_initial_pose|send_goal|'
        'send_gps_goal|start_area_search|cancel_task|save_map|load_editable_map|'
        'save_editable_map|load_road_network|save_road_network'
    )
    service_whitelist = [ns_pattern('/manager/(' + manager_services + ')')]
    workspace_root = os.path.dirname(os.path.dirname(get_package_prefix('robot_manager')))

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('project_root', default_value=os.environ.get('OUTDOOR_NAV_ROOT', workspace_root)),
        DeclareLaunchArgument('navigation_params_file', default_value=''),
        DeclareLaunchArgument('use_foxglove', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('foxglove_address', default_value='0.0.0.0'),
        Node(
            package='robot_manager', executable='robot_manager_node', name='robot_manager',
            namespace=namespace, output='screen',
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
            parameters=[{'project_root': project_root, 'navigation_params_file': params_file,
                         'max_editable_map_cells': 8000000, 'allow_unknown_goal_cells': True}],
        ),
        Node(
            package='robot_manager', executable='telemetry_bridge_node', name='telemetry_bridge',
            namespace=namespace, output='screen',
            parameters=[{'cloud_input':'cloud_registered_body', 'cloud_input_fallback':'/cloud_registered_body',
                         'max_cloud_points':15000, 'max_static_map_points':60000,
                         'cloud_rate_hz':2.0, 'costmap_rate_hz':2.0,
                         'path_rate_hz':5.0, 'odom_rate_hz':10.0, 'static_map_period_sec':15.0}],
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port':8765, 'address':LaunchConfiguration('foxglove_address'), 'topic_whitelist':topic_whitelist,
                'service_whitelist':service_whitelist, 'client_topic_whitelist':['(?!)'],
                'param_whitelist':['(?!)'], 'capabilities':['services','connectionGraph'],
                'send_buffer_limit':24000000, 'max_qos_depth':1, 'num_threads':2,
                'message_backlog_size':32, 'remote_access':False, 'tls':False,
            }],
            condition=IfCondition(use_foxglove),
        ),
    ])
, '^/diagnostics_agg
        ns_pattern('/telemetry/pcd_map'), ns_pattern('/telemetry/lidar'), ns_pattern('/telemetry/odom'),
        ns_pattern('/telemetry/local_costmap'), ns_pattern('/telemetry/global_costmap'),
        ns_pattern('/telemetry/teb_local_plan'), ns_pattern('/telemetry/teb_global_plan'),
        ns_pattern('/telemetry/teb_candidate_plan'), ns_pattern('/telemetry/teb_markers'),
        ns_pattern('/teb_feedback'), ns_pattern('/teb_poses'), ns_pattern('/teb_local_plan'),
        ns_pattern('/teb_global_plan'), ns_pattern('/teb_candidate_plan'), ns_pattern('/teb_markers'),
        ns_pattern('/global_path'), ns_pattern('/global_plan'), ns_pattern('/received_global_plan'),
        ns_pattern('/local_costmap/costmap'), ns_pattern('/global_costmap/costmap'), ns_pattern('/goal_pose'),
    ]
    manager_services = (
        'get_status|list_maps|start_mode|stop_mode|set_initial_pose|send_goal|'
        'send_gps_goal|start_area_search|cancel_task|save_map|load_editable_map|'
        'save_editable_map|load_road_network|save_road_network'
    )
    service_whitelist = [ns_pattern('/manager/(' + manager_services + ')')]
    workspace_root = os.path.dirname(os.path.dirname(get_package_prefix('robot_manager')))

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('project_root', default_value=os.environ.get('OUTDOOR_NAV_ROOT', workspace_root)),
        DeclareLaunchArgument('navigation_params_file', default_value=''),
        DeclareLaunchArgument('use_foxglove', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('foxglove_address', default_value='0.0.0.0'),
        Node(
            package='robot_manager', executable='robot_manager_node', name='robot_manager',
            namespace=namespace, output='screen',
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
            parameters=[{'project_root': project_root, 'navigation_params_file': params_file,
                         'max_editable_map_cells': 8000000, 'allow_unknown_goal_cells': True}],
        ),
        Node(
            package='robot_manager', executable='telemetry_bridge_node', name='telemetry_bridge',
            namespace=namespace, output='screen',
            parameters=[{'cloud_input':'cloud_registered_body', 'cloud_input_fallback':'/cloud_registered_body',
                         'max_cloud_points':15000, 'max_static_map_points':60000,
                         'cloud_rate_hz':2.0, 'costmap_rate_hz':2.0,
                         'path_rate_hz':5.0, 'odom_rate_hz':10.0}],
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port':8765, 'address':LaunchConfiguration('foxglove_address'), 'topic_whitelist':topic_whitelist,
                'service_whitelist':service_whitelist, 'client_topic_whitelist':['(?!)'],
                'param_whitelist':['(?!)'], 'capabilities':['services','connectionGraph'],
                'send_buffer_limit':24000000, 'max_qos_depth':1, 'num_threads':2,
                'message_backlog_size':32, 'remote_access':False, 'tls':False,
            }],
            condition=IfCondition(use_foxglove),
        ),
    ])
, ns_pattern('/diagnostics'),
        ns_pattern('/telemetry/pcd_map'), ns_pattern('/telemetry/lidar'), ns_pattern('/telemetry/odom'),
        ns_pattern('/telemetry/local_costmap'), ns_pattern('/telemetry/global_costmap'),
        ns_pattern('/telemetry/teb_local_plan'), ns_pattern('/telemetry/teb_global_plan'),
        ns_pattern('/telemetry/teb_candidate_plan'), ns_pattern('/telemetry/teb_markers'),
        ns_pattern('/teb_feedback'), ns_pattern('/teb_poses'), ns_pattern('/teb_local_plan'),
        ns_pattern('/teb_global_plan'), ns_pattern('/teb_candidate_plan'), ns_pattern('/teb_markers'),
        ns_pattern('/global_path'), ns_pattern('/global_plan'), ns_pattern('/received_global_plan'),
        ns_pattern('/local_costmap/costmap'), ns_pattern('/global_costmap/costmap'), ns_pattern('/goal_pose'),
    ]
    manager_services = (
        'get_status|list_maps|start_mode|stop_mode|set_initial_pose|send_goal|'
        'send_gps_goal|start_area_search|cancel_task|save_map|load_editable_map|'
        'save_editable_map|load_road_network|save_road_network'
    )
    service_whitelist = [ns_pattern('/manager/(' + manager_services + ')')]
    workspace_root = os.path.dirname(os.path.dirname(get_package_prefix('robot_manager')))

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('project_root', default_value=os.environ.get('OUTDOOR_NAV_ROOT', workspace_root)),
        DeclareLaunchArgument('navigation_params_file', default_value=''),
        DeclareLaunchArgument('use_foxglove', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('foxglove_address', default_value='0.0.0.0'),
        Node(
            package='robot_manager', executable='robot_manager_node', name='robot_manager',
            namespace=namespace, output='screen',
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
            parameters=[{'project_root': project_root, 'navigation_params_file': params_file,
                         'max_editable_map_cells': 8000000, 'allow_unknown_goal_cells': True}],
        ),
        Node(
            package='robot_manager', executable='telemetry_bridge_node', name='telemetry_bridge',
            namespace=namespace, output='screen',
            parameters=[{'cloud_input':'cloud_registered_body', 'cloud_input_fallback':'/cloud_registered_body',
                         'max_cloud_points':15000, 'max_static_map_points':60000,
                         'cloud_rate_hz':2.0, 'costmap_rate_hz':2.0,
                         'path_rate_hz':5.0, 'odom_rate_hz':10.0}],
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port':8765, 'address':LaunchConfiguration('foxglove_address'), 'topic_whitelist':topic_whitelist,
                'service_whitelist':service_whitelist, 'client_topic_whitelist':['(?!)'],
                'param_whitelist':['(?!)'], 'capabilities':['services','connectionGraph'],
                'send_buffer_limit':24000000, 'max_qos_depth':1, 'num_threads':2,
                'message_backlog_size':32, 'remote_access':False, 'tls':False,
            }],
            condition=IfCondition(use_foxglove),
        ),
    ])
