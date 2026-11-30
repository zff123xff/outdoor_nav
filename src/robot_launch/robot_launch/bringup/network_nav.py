"""Road topology navigation using a PCD or 2D occupancy map."""
import os
import yaml

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from robot_launch.bringup import nav2, real_common
from robot_launch.bringup.source import ComponentSource


def _compose(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    directory = LaunchConfiguration('map_directory').perform(context).strip()
    requested = LaunchConfiguration('map_source').perform(context).strip().lower()
    if not ns or not os.path.isdir(directory):
        raise RuntimeError('network_nav requires a valid map_directory')
    net = os.path.join(directory, 'net.yaml')
    if not os.path.isfile(net):
        raise RuntimeError('network_nav requires net.yaml in map_directory')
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
    if source == 'grid' and not os.path.isfile(grid_yaml):
        raise RuntimeError('2D mode requires map.yaml')
    if source == 'grid':
        with open(grid_yaml, encoding='utf-8') as stream:
            metadata = yaml.safe_load(stream) or {}
        image = metadata.get('image', '')
        image_path = image if os.path.isabs(image) else os.path.join(directory, image)
        if not image or not os.path.isfile(image_path):
            raise RuntimeError('2D map.yaml image file is missing: ' + str(image))

    ns_map, ns_odom, ns_base = ns + '/map', ns + '/odom', ns + '/base_link'
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    actions = [real_common.go2w_driver(),
        IncludeLaunchDescription(ComponentSource(nav2.generate_launch_description),
            launch_arguments={
                'robot_namespace': ns, 'params_file': LaunchConfiguration('params_file'),
                'use_mid360': LaunchConfiguration('use_mid360'),
                'use_foxglove': LaunchConfiguration('use_foxglove'),
                'nav_cmd_vel_topic': 'cmd_vel_nav_raw', 'odom_topic': 'odom',
                'use_static_map_odom': 'false', 'use_nav2_input_bridge': 'true',
                'input_odom_topic': 'Odometry', 'input_odom_fallback_topic': '',
                'use_straight_planner': 'false', 'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items())]
    if source == 'pcd':
        actions.extend([
            IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('lio_backend'), 'launch', 'slam.launch.py'])),
                launch_arguments={'robot_namespace': ns, 'mode': 'localization',
                                  'map_path': pcd, 'map_frame': ns_map,
                                  'odom_frame': ns_odom, 'body_frame': ns_base,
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
        actions.extend([
            Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio',
                 namespace=ns, output='screen', parameters=[config, {
                     'use_sim_time': sim_time,
                     'common.odom_frame': ns_odom, 'common.body_frame': ns_base,
                     'common.lid_topic': 'livox/lidar', 'common.imu_topic': 'livox/imu',
                     'pcd_save.pcd_save_en': False}]),
            Node(package='robot_launch', executable='cloud_to_scan', name='cloud_to_scan',
                 namespace=ns, output='screen',
                 parameters=[{'cloud_topic': 'livox/lidar', 'scan_topic': 'scan',
                              'use_sim_time': sim_time}]),
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 namespace=ns, output='screen',
                 parameters=[{'yaml_filename': grid_yaml, 'frame_id': ns_map,
                              'use_sim_time': sim_time}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 namespace=ns, output='screen',
                 parameters=[{'global_frame_id': ns_map, 'odom_frame_id': ns_odom,
                              'base_frame_id': ns_base, 'scan_topic': 'scan',
                              'tf_broadcast': True, 'set_initial_pose': False,
                              'use_sim_time': sim_time}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='localization_lifecycle_manager', namespace=ns, output='screen',
                 parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl'],
                              'use_sim_time': sim_time}]),
        ])
    actions.extend([
        Node(package='nav2_net_planner', executable='net_planner_action_server',
             name='net_planner_action_server', namespace=ns, output='screen',
             parameters=[{'topo_map_path': net, 'global_frame': ns_map,
                          'robot_base_frame': ns_base, 'use_sim_time': sim_time}]),
        Node(package='nav2_net_system', executable='net_navigator_node',
             name='net_navigator', namespace=ns, output='screen',
             parameters=[{'global_frame': ns_map, 'robot_base_frame': ns_base,
                          'follow_path_action': 'follow_path',
                          'compute_path_action': 'compute_path_to_pose',
                          'controller_id': 'FollowPath',
                          'goal_checker_id': 'general_goal_checker',
                          'use_sim_time': sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='net_lifecycle_manager', namespace=ns, output='screen',
             parameters=[{'autostart': True, 'node_names': ['net_navigator'],
                          'use_sim_time': sim_time}]),
        real_common.coordination(require_task_lease=False, require_localization_state=False),
        real_common.twist_mux(), real_common.remote_override(),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_compose)])
