"""LiDAR mapping/localization plus SearchRegion -> co-search execution."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from robot_launch.bringup import nav2, real_common
from robot_launch.bringup.source import ComponentSource


def _map_to_odom_adapter(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    return [Node(
        package='robot_launch', executable='map_to_odom_tf_adapter', name='map_to_odom_tf_adapter',
        namespace=namespace, output='screen', parameters=[{
            'map_frame': namespace + '/map', 'odom_frame': namespace + '/odom',
            'correction_topic': 'map_to_odom',
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            # New and existing maps both wait for a backend timestamped
            # relation. New-map mode initializes it from the first valid
            # base_link pose; do not publish a premature identity transform.
            'identity_until_correction': False,
        }])]


def _co_search_executor(context):
    config = LaunchConfiguration('area_search_config').perform(context)
    if LaunchConfiguration('enable_area_search').perform(context).lower() != 'true':
        return []
    if not os.path.isfile(config):
        raise RuntimeError('area_search_config does not exist: ' + config)
    return [Node(package='co_search_nav', executable='co_search_executor',
                 name='area_search_co_search', namespace=LaunchConfiguration('robot_namespace'),
                 output='screen', arguments=['--ros-args', '--disable-stdout-logs'],
                 parameters=[{
                     'config_file': config,
                     'navigation_params_file': LaunchConfiguration('params_file'),
                     'publish_odom_relay': False,
                     'odom_input_topic': 'Odometry',
                     'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 }])]


def _validate_inputs(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not namespace:
        raise RuntimeError('robot_namespace must not be empty')
    import re
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', namespace):
        raise RuntimeError('robot_namespace is not a valid ROS namespace')
    output_dir = LaunchConfiguration('map_output_dir').perform(context).strip()
    if not output_dir:
        raise RuntimeError('lidar_mapping requires map_output_dir')
    map_path = LaunchConfiguration('map_path').perform(context).strip()
    if map_path and not os.path.isfile(map_path):
        raise RuntimeError('map_path is not a file: ' + map_path)
    config = LaunchConfiguration('area_search_config').perform(context)
    if LaunchConfiguration('enable_area_search').perform(context).lower() == 'true' and not os.path.isfile(config):
        raise RuntimeError('area_search_config does not exist: ' + config)
    return []


def generate_launch_description():
    ns = LaunchConfiguration('robot_namespace')
    share = get_package_share_directory('robot_launch')
    params = LaunchConfiguration('params_file')
    lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('lio_backend'), 'launch', 'slam.launch.py'])),
        launch_arguments={
            'robot_namespace': ns,
            'mode': 'mapping',
            'map_path': LaunchConfiguration('map_path'),
            'output_dir': LaunchConfiguration('map_output_dir'),
            'pcd_only': LaunchConfiguration('pcd_only'),
            'map_frame': [ns, '/map'],
            'odom_frame': [ns, '/odom'],
            'imu_frame': [ns, '/imu_link'],
            'params_file': params,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'diagnostics_enabled': LaunchConfiguration('diagnostics_enabled'),
        }.items())
    nav2_launch = IncludeLaunchDescription(
        ComponentSource(nav2.generate_launch_description),
        launch_arguments={
            'robot_namespace': ns, 'params_file': params,
            'use_mid360': LaunchConfiguration('use_mid360'),
            'use_foxglove': LaunchConfiguration('use_foxglove'),
            'nav_cmd_vel_topic': 'cmd_vel_nav_raw', 'odom_topic': 'odom',
            'use_static_map_odom': 'false', 'use_nav2_input_bridge': 'true',
            'input_odom_topic': 'Odometry', 'input_odom_fallback_topic': '',
            'publish_base_odometry': 'true',
            'use_straight_planner': 'false', 'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items())
    # This first integration routes the existing AreaSearch action directly to
    # co-search. The V2 lease service is not yet part of that action contract;
    # readiness and the velocity gate remain enabled, with no task lease.
    coordination = real_common.coordination(
        require_task_lease=False, require_localization_state=False)
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('diagnostics_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'go2w_nav2.yaml')),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('map_output_dir', default_value=''),
        DeclareLaunchArgument('pcd_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_area_search', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_mid360', default_value='true'),
        DeclareLaunchArgument('use_go2w_driver', default_value='true'),
        DeclareLaunchArgument('use_foxglove', default_value='false'),
        DeclareLaunchArgument('area_search_config', default_value=os.path.join(
            get_package_share_directory('co_search_nav'), 'config', 'area_search.yaml')),
        OpaqueFunction(function=_validate_inputs),
        real_common.go2w_driver(),
        nav2_launch,
        lio_launch,
        OpaqueFunction(function=_map_to_odom_adapter),
        coordination,
        real_common.twist_mux(),
        real_common.remote_override(),
        OpaqueFunction(function=_co_search_executor),
    ])
