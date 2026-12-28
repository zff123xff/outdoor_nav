"""Dedicated mapping LIO; saved-map navigation uses backend.launch.py."""
from datetime import datetime, timezone
import signal

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from robot_launch.bringup.tf_extrinsics import read_mounts
import os


def _exit_event_handler(action, component_name):
    def on_exit(event, _context):
        returncode = event.returncode
        if returncode < 0:
            exit_kind = 'SIGNAL_TERMINATED'
            signal_number = -returncode
            try:
                signal_name = signal.Signals(signal_number).name
            except ValueError:
                signal_name = 'UNKNOWN'
        elif returncode == 0:
            exit_kind = 'NORMAL_EXIT'
            signal_number = 0
            signal_name = 'NONE'
        else:
            exit_kind = 'ABNORMAL_EXIT'
            signal_number = 0
            signal_name = 'NONE'
        stamp = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        get_logger('lio_backend.process_exit').info(
            f'PROCESS_EXIT name={component_name} launch_name={event.process_name} '
            f'pid={event.pid} return_code={returncode} signal={signal_number}:{signal_name} '
            f'kind={exit_kind} time_utc={stamp}')
        return []
    return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))


def make_nodes(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not ns:
        raise ValueError('robot_namespace must not be empty')
    mode = LaunchConfiguration('mode').perform(context)
    map_path = LaunchConfiguration('map_path').perform(context)
    output_dir = LaunchConfiguration('output_dir').perform(context)
    if mode == 'mapping' and not output_dir:
        raise ValueError('mapping requires output_dir')
    if mode != 'mapping':
        raise ValueError('Use backend.launch.py for localization with hardware FAST-LIO')
    odom_frame = LaunchConfiguration('odom_frame').perform(context) or f'{ns}/odom'
    imu_frame = LaunchConfiguration('imu_frame').perform(context) or f'{ns}/imu_link'
    map_frame = LaunchConfiguration('map_frame').perform(context) or f'{ns}/map'
    config = PathJoinSubstitution([FindPackageShare('fast_lio'), 'config', 'mid360.yaml'])
    params_file = LaunchConfiguration('params_file').perform(context)
    mounts = read_mounts(params_file, ns)
    sim_time = LaunchConfiguration('use_sim_time')
    backend_config = LaunchConfiguration('backend_config').perform(context)
    if not os.path.isfile(backend_config):
        raise RuntimeError(f'Backend configuration not found: {backend_config}')
    mapping = mode == 'mapping'
    def remap(topics):
        return [(topic, 'mapping/' + topic) for topic in topics] if mapping else []
    fast_lio_node = Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio_mapping' if mapping else 'fast_lio',
             namespace=ns, output='screen', arguments=['--ros-args', '--disable-stdout-logs'],
             parameters=[config, {
                 'use_sim_time': sim_time,
                 'diagnostics_enabled': LaunchConfiguration('diagnostics_enabled'),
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
                 'publish.imu_propagation_seed': False,
                 'publish.mapping_quality': mapping and bool(map_path),
             }], remappings=remap(('Odometry','cloud_registered','cloud_registered_body','cloud_effected','Laser_map','path','lio_frame_diagnostics','lio_mapping_quality','map_save')))
    backend_node = Node(package='lio_backend', executable='lio_backend_node', name='lio_backend_mapping' if mapping else 'lio_backend',
             namespace=ns, output='screen', parameters=[backend_config, {
                 'use_sim_time': sim_time,
                 'diagnostics_enabled': LaunchConfiguration('diagnostics_enabled'),
                 'mode': mode,
                 'map_path': map_path,
                 'output_dir': output_dir,
                 'require_grid_export': mode == 'mapping',
                 'pcd_only': LaunchConfiguration('pcd_only'),
                 'map_frame': map_frame,
                 'odom_frame': odom_frame,
                 'base_frame': f'{ns}/base_link',
                 'imu_frame': imu_frame,
                 'lidar_frame': f'{ns}/livox_frame',
                 'odom_topic': 'Odometry',
                  'imu_cloud_topic': 'cloud_registered_body',
             }], remappings=remap(('Odometry','cloud_registered_body','initialpose','map_to_odom',
                 'localization_correction','localization_correction_status','backend_status',
                 'optimize_and_save_map','reload_map','clear_localization','slam/occupancy_grid',
                 'slam/mapping_cloud','lio_mapping_quality','slam/incremental_tentative_cloud','slam/incremental_mapping_status','dynamic_new_voxels',
                 'dynamic_removed_voxels','slam/static_map_diagnostics','slam/backend_diagnostics')))
    occupancy_grid_node = Node(package='lio_backend', executable='slam_occupancy_grid_node', name='slam_occupancy_grid',
             namespace=ns, output='screen', parameters=[{
                 'use_sim_time': sim_time,
                 'diagnostics_enabled': LaunchConfiguration('diagnostics_enabled'),
                 'cloud_topic': 'cloud_registered_body',
                 'map_topic': 'slam/occupancy_grid',
                 'pose_topic': 'slam/map_pose',
                 'map_frame': map_frame,
                 'odom_frame': f'{ns}/odom' if mapping else odom_frame,
                 'odom_topic': 'Odometry',
                 'base_frame': f'{ns}/base_link',
                 'lidar_frame': f'{ns}/livox_frame',
                 'tf_queue_capacity': 30,
                 'tf_wait_timeout_ms': 750,
                 'resolution': LaunchConfiguration('grid_resolution'),
                 'width': LaunchConfiguration('grid_width'),
                 'height': LaunchConfiguration('grid_height'),
                 'origin_x': LaunchConfiguration('grid_origin_x'),
                 'origin_y': LaunchConfiguration('grid_origin_y'),
                 'z_min': LaunchConfiguration('grid_z_min'),
                 'z_max': LaunchConfiguration('grid_z_max'),
             }], remappings=remap(('Odometry','cloud_registered_body','slam/occupancy_grid','slam/map_pose')))
    return [
        _exit_event_handler(fast_lio_node, 'fastlio_mapping'),
        _exit_event_handler(backend_node, 'lio_backend_node'),
        _exit_event_handler(occupancy_grid_node, 'slam_occupancy_grid_node'),
        fast_lio_node,
        backend_node,
        occupancy_grid_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend_config', default_value=PathJoinSubstitution([
            FindPackageShare('lio_backend'), 'config', 'backend.yaml'])),
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping']),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('pcd_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_frame', default_value=''),
        DeclareLaunchArgument('odom_frame', default_value=''),
        DeclareLaunchArgument('imu_frame', default_value=''),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            get_package_share_directory('robot_launch'), 'config', 'go2w_nav2.yaml')),
        DeclareLaunchArgument('grid_resolution', default_value='0.1'),
        DeclareLaunchArgument('grid_width', default_value='400'),
        DeclareLaunchArgument('grid_height', default_value='400'),
        DeclareLaunchArgument('grid_origin_x', default_value='-20.0'),
        DeclareLaunchArgument('grid_origin_y', default_value='-20.0'),
        DeclareLaunchArgument('grid_z_min', default_value='0.10'),
        DeclareLaunchArgument('grid_z_max', default_value='2.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('diagnostics_enabled', default_value='false',
                              choices=['true', 'false']),
        OpaqueFunction(function=make_nodes),
    ])

