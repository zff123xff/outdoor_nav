"""Select one navigation composition; hardware and Operator are separate."""
import importlib
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from robot_launch.bringup.real_modes import MODES, describe, get_mode, require_ready, resolve_options, EXTERNAL_SWITCHES
from robot_launch.bringup.source import ComponentSource


MODE_ARGUMENTS = (
    'robot_namespace', 'localization_source', 'use_auto_origin', 'mqtt', 'inspection_search_mode',
    'enable_area_search', 'pcd_only', 'use_sim_time', 'use_gps_lio_cloud',
)


def bringup(context):
    if 'enable_lio_velocity_aiding' in context.launch_configurations:
        raise ValueError('enable_lio_velocity_aiding belongs to hardware.launch.py; '
                         'use use_gps_lio_cloud for GPS navigation')
    name = LaunchConfiguration('nav_mode').perform(context)
    mode = get_mode(name)
    options = {key: LaunchConfiguration(key).perform(context) for key in MODE_ARGUMENTS}
    # Reject old hardware-enabling arguments. A false value remains harmless
    # for old navigation-only commands during deployment migration.
    options.update({k: context.launch_configurations[k] for k in EXTERNAL_SWITCHES
                    if k in context.launch_configurations})
    resolved = resolve_options(name, options)
    summary = describe(name, resolved)
    if LaunchConfiguration('describe_mode').perform(context).lower() == 'true':
        return [LogInfo(msg=summary)]
    # Must precede importing the selected component, package lookup and Node creation.
    require_ready(name)
    context.launch_configurations.update(resolved)
    component = importlib.import_module(mode.factory_module)
    return [LogInfo(msg=summary), IncludeLaunchDescription(
        ComponentSource(component.generate_launch_description))]


def generate_launch_description():
    share = get_package_share_directory('robot_launch')
    return LaunchDescription([
        DeclareLaunchArgument('nav_mode', default_value='gps_navigation', choices=list(MODES),
                              description='GPS navigation, LiDAR mapping, or indoor map navigation.'),
        DeclareLaunchArgument('describe_mode', default_value='false', choices=['true', 'false'],
                              description='Print selected components and return without creating nodes.'),
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('navigation_only', default_value='true', choices=['true'],
                              description='Process ownership marker; this entry never launches hardware.'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false'],
                              description='Use /clock for simulation; keep false on the real robot.'),
        DeclareLaunchArgument('localization_source', default_value='auto'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'go2w_nav2.yaml'),
                              description='Existing GPS navigation YAML; LiDAR profiles are not integrated yet.'),
        DeclareLaunchArgument('use_gps_lio_cloud', default_value='auto', choices=['auto', 'true', 'false'],
                              description='GPS only: select the existing hardware auxiliary cloud. '
                                          'Auto selects it for physical navigation with external MID360.'),
        DeclareLaunchArgument('use_auto_origin', default_value='auto',
                              description='Set YAML FCU origin once and track readback; false only for prealigned simulation odometry.'),
        DeclareLaunchArgument('mqtt', default_value='false'),
        DeclareLaunchArgument('address', default_value='tcp://127.0.0.1:1883'),
        DeclareLaunchArgument('mqtt_username', default_value=''),
        DeclareLaunchArgument('mqtt_passwd', default_value=''),
        DeclareLaunchArgument('inspection_search_mode', default_value='false'),
        DeclareLaunchArgument('enable_area_search', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('pcd_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_directory', default_value='', description='Map directory with an optimized PCD or map.yaml.'),
        DeclareLaunchArgument('map_source', default_value='auto', choices=['auto', 'pcd', 'grid'],
                              description='PCD localization reuses map.yaml when present, otherwise generates a temporary grid; grid uses AMCL.'),
        DeclareLaunchArgument('global_planner_mode', default_value='omni', choices=['omni', 'road'],
                              description='Use road graph with Omni A* connectors for PCD/grid or GPS navigation; GPS omni retains straight planning.'),
        DeclareLaunchArgument('pcd_grid_resolution', default_value='0.2',
                              description='Resolution in metres of the 2D planning grid generated from a PCD.'),
        DeclareLaunchArgument('tomogram_path', default_value='',
                              description='Optional PCT .pickle multilayer planning map paired with the localization PCD.'),
        DeclareLaunchArgument('map_path', default_value='', description='Optional existing PCD for incremental LiDAR mapping.'),
        DeclareLaunchArgument('map_output_dir', default_value='', description='LiDAR map version output directory.'),
        DeclareLaunchArgument('area_search_config', default_value=os.path.join(
            get_package_share_directory('co_search_nav'), 'config', 'area_search.yaml'),
            description='Optional co-search task/search configuration YAML.'),
        OpaqueFunction(function=bringup),
    ])
