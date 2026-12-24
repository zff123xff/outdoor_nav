"""Map navigation: PCD or AMCL localization, grid planning, live cloud avoidance."""
import os
import shutil
import subprocess
import tempfile
import yaml
from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from robot_launch.bringup import nav2, real_common
from robot_launch.bringup.source import ComponentSource
from robot_launch.bringup.tf_extrinsics import read_mounts


def _generate_grid_from_pcd(pcd, resolution):
    directory = tempfile.mkdtemp(prefix='indoor_pcd_grid_')
    executable = os.path.join(get_package_prefix('lio_backend'), 'lib', 'lio_backend', 'pcd_to_grid')
    try:
        result = subprocess.run([executable, pcd, directory, str(resolution)],
                                capture_output=True, text=True, timeout=120, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        shutil.rmtree(directory)
        raise RuntimeError(f'PCD grid generation failed: {exc}') from exc
    if result.returncode != 0:
        shutil.rmtree(directory)
        raise RuntimeError('PCD grid generation failed: ' + result.stderr.strip())
    return os.path.join(directory, 'map.yaml')


def _compose(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    directory = LaunchConfiguration('map_directory').perform(context).strip()
    requested = LaunchConfiguration('map_source').perform(context).strip().lower()
    if not ns or not os.path.isdir(directory):
        raise RuntimeError('network_nav requires a valid map_directory')
    pcd = LaunchConfiguration('map_path').perform(context).strip()
    if not pcd:
        pcd = next((os.path.join(directory, name) for name in ('optimized_map.pcd', 'map.pcd')
                    if os.path.isfile(os.path.join(directory, name))), '')
    grid_yaml = os.path.join(directory, 'map.yaml')
    if requested not in ('auto', 'pcd', 'grid'):
        raise RuntimeError('map_source must be auto, pcd, or grid')
    source = ('pcd' if pcd else 'grid') if requested == 'auto' else requested
    if source == 'pcd' and not os.path.isfile(pcd):
        raise RuntimeError('PCD mode requires a PCD path')
    tomogram = LaunchConfiguration('tomogram_path').perform(context).strip()
    if tomogram and not os.path.isabs(tomogram):
        tomogram = os.path.join(directory, tomogram)
    if tomogram and (source != 'pcd' or not os.path.isfile(tomogram)):
        raise RuntimeError('tomogram_path requires PCD localization and an existing .pickle file')
    planner_mode = LaunchConfiguration('global_planner_mode', default='omni').perform(context)
    road_graph = os.path.abspath(os.path.join(directory, 'net.yaml'))
    if planner_mode == 'road':
        if tomogram:
            raise RuntimeError('Road planning requires grid planning, not Tomogram')
        if not os.path.isfile(road_graph):
            raise RuntimeError('Road planning requires net.yaml in map_directory')
    if tomogram:
        grid_yaml = ''
    elif source == 'pcd':
        if not os.path.isfile(grid_yaml):
            resolution = LaunchConfiguration('pcd_grid_resolution').perform(context)
            grid_yaml = _generate_grid_from_pcd(pcd, resolution)
    elif not os.path.isfile(grid_yaml):
        raise RuntimeError('Grid localization requires map.yaml in map_directory')
    if grid_yaml:
        with open(grid_yaml, encoding='utf-8') as stream:
            metadata = yaml.safe_load(stream) or {}
        image = metadata.get('image', '')
        image_path = image if os.path.isabs(image) else os.path.join(os.path.dirname(grid_yaml), image)
        if not image or not os.path.isfile(image_path):
            raise RuntimeError('2D map.yaml image file is missing: ' + str(image))

    ns_map, ns_odom, ns_base = ns + '/map', ns + '/odom', ns + '/base_link'
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    planner_params = nav2._rewrite_params_with_namespace(
        context, LaunchConfiguration('params_file'), LaunchConfiguration('robot_namespace'))
    actions = [real_common.go2w_driver(),
        IncludeLaunchDescription(ComponentSource(nav2.generate_launch_description),
            launch_arguments={
                'robot_namespace': ns, 'params_file': LaunchConfiguration('params_file'),
                'use_mid360': LaunchConfiguration('use_mid360'),
                'use_foxglove': LaunchConfiguration('use_foxglove'),
                'nav_cmd_vel_topic': 'cmd_vel_nav_raw', 'odom_topic': 'odom',
                'use_static_map_odom': 'false', 'use_nav2_input_bridge': 'true',
                'use_independent_localization_correction': 'true' if source == 'pcd' else 'false',
                'input_odom_topic': 'Odometry', 'input_odom_fallback_topic': '',
                'publish_base_odometry': 'true',
                'use_straight_planner': 'false', 'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items())]
    if grid_yaml:
        actions.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 namespace=ns, output='screen',
                 parameters=[{'yaml_filename': grid_yaml, 'frame_id': ns_map,
                              'use_sim_time': sim_time}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='map_lifecycle_manager', namespace=ns, output='screen',
                 parameters=[{'autostart': True, 'node_names': ['map_server'],
                              'use_sim_time': sim_time}]),
        ])
    if source == 'pcd':
        actions.extend([
            IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('lio_backend'), 'launch', 'slam.launch.py'])),
                launch_arguments={'robot_namespace': ns, 'mode': 'localization',
                                  'map_path': pcd, 'map_frame': ns_map,
                                  'odom_frame': ns_odom, 'imu_frame': ns + '/imu_link',
                                  'params_file': LaunchConfiguration('params_file'),
                                  'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
            Node(package='robot_launch', executable='map_to_odom_tf_adapter',
                 name='map_to_odom_tf_adapter', namespace=ns, output='screen',
                 parameters=[{'map_frame': ns_map, 'odom_frame': ns_odom,
                              'correction_topic': 'map_to_odom',
                              'identity_until_correction': False,
                              'use_sim_time': sim_time}]),
        ])
    else:
        config = PathJoinSubstitution([FindPackageShare('fast_lio'), 'config', 'mid360.yaml'])
        mounts = read_mounts(LaunchConfiguration('params_file').perform(context), ns)
        actions.extend([
            Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio',
                 namespace=ns, output='screen', parameters=[config, {
                     'use_sim_time': sim_time,
                     'common.odom_frame': ns_odom, 'common.body_frame': ns + '/imu_link',
                     'common.lid_topic': 'livox/lidar', 'common.imu_topic': 'livox/imu',
                     'mapping.extrinsic_est_en': False,
                     'mapping.extrinsic_T': mounts['fastlio_extrinsic_T'],
                     'mapping.extrinsic_R': mounts['fastlio_extrinsic_R'],
                     'pcd_save.pcd_save_en': False}]),
            Node(package='robot_launch', executable='cloud_to_scan', name='cloud_to_scan',
                 namespace=ns, output='screen',
                 parameters=[{'cloud_topic': 'livox/lidar', 'scan_topic': 'scan',
                              'use_sim_time': sim_time}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 namespace=ns, output='screen',
                 parameters=[{'global_frame_id': ns_map, 'odom_frame_id': ns_odom,
                              'base_frame_id': ns_base, 'scan_topic': 'scan',
                              'tf_broadcast': True, 'set_initial_pose': False,
                              'use_sim_time': sim_time}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='localization_lifecycle_manager', namespace=ns, output='screen',
                 parameters=[{'autostart': True, 'node_names': ['amcl'],
                              'use_sim_time': sim_time}]),
        ])
    if tomogram:
        actions.append(Node(package='robot_launch', executable='tomogram_planner',
                            name='tomogram_planner', namespace=ns, output='screen',
                            parameters=[{'tomogram_path': tomogram, 'global_frame': ns_map,
                                         'robot_base_frame': ns_base, 'use_sim_time': sim_time}]))
    else:
        overrides = {'use_sim_time': sim_time}
        if planner_mode == 'road':
            overrides.update({'planner_plugins': ['GridBased'],
                              'GridBased.plugin': 'nav2_road_network_planner/RoadNetworkPlanner',
                              'GridBased.graph_file': road_graph})
        actions.append(Node(package='nav2_planner', executable='planner_server',
                            name='planner_server', namespace=ns, output='screen',
                            parameters=[planner_params, overrides]))
    actions.extend([
        Node(package='nav2_net_system', executable='net_navigator_node',
             name='net_navigator', namespace=ns, output='screen',
             parameters=[{'global_frame': ns_map, 'robot_base_frame': ns_base,
                          'follow_path_action': 'follow_path',
                          'compute_path_action': 'compute_path_to_pose',
                          'controller_id': 'FollowPath',
                          'goal_checker_id': 'general_goal_checker',
                          'require_localization_ready': source == 'pcd',
                          'use_sim_time': sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='net_lifecycle_manager', namespace=ns, output='screen',
             parameters=[{'autostart': True, 'node_names':
                          ['net_navigator'] if tomogram else ['planner_server', 'net_navigator'],
                          'use_sim_time': sim_time}]),
        real_common.coordination(require_task_lease=False, require_localization_state=False),
        real_common.twist_mux(), real_common.remote_override(),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_compose)])
