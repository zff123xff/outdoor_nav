"""Existing point-mode composition, including the legacy primitive pipeline.

Selected lazily by real.launch.py; indoor and road modes never include it.
"""
from robot_launch.bringup.source import ComponentSource
from robot_launch.bringup import nav2, pipeline, real_common


import os
import math
import tempfile
import yaml
from pathlib import Path

from yolo_detector.targets import DEFAULT_TARGETS_FILE
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, SetLaunchConfiguration, LogInfo
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _prepare_gps_road(context):
    mode = LaunchConfiguration('global_planner_mode', default='omni').perform(context)
    if mode != 'road':
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        return [SetLaunchConfiguration('gps_road_area_frame', '/'.join(filter(None, (ns, 'map'))))]
    if LaunchConfiguration("use_auto_origin").perform(context).lower() != "true":
        raise RuntimeError("GPS road navigation requires the selected GPS origin alignment")
    from multi_goal_to_gp_goal.georeference import road_reference_frame
    from robot_launch.bringup.network_nav import _generate_grid_from_pcd
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    directory = Path(LaunchConfiguration('map_directory').perform(context))
    if not str(LaunchConfiguration('map_directory').perform(context)).strip() or not directory.is_dir():
        raise RuntimeError('GPS road navigation requires a map directory')
    pcd = LaunchConfiguration('map_path').perform(context)
    if not pcd:
        pcd = next((str(directory / n) for n in ('optimized_map.pcd', 'map.pcd')
                    if (directory / n).is_file()), '')
    if not pcd or not Path(pcd).is_file():
        raise RuntimeError('GPS road navigation requires a PCD')
    if LaunchConfiguration('tomogram_path', default='').perform(context):
        raise RuntimeError('GPS road navigation does not support Tomogram')
    graph = directory / 'net.yaml'
    alignment = road_reference_frame(graph.read_text(encoding='utf-8'))
    grid = directory / 'map.yaml'
    if not grid.is_file():
        grid = Path(_generate_grid_from_pcd(pcd, LaunchConfiguration('pcd_grid_resolution').perform(context)))
    metadata = yaml.safe_load(grid.read_text(encoding='utf-8')) or {}
    if not metadata.get('image') or not (grid.parent / metadata['image']).is_file():
        raise RuntimeError('Invalid map.yaml image')
    original = LaunchConfiguration('params_file').perform(context)
    data = yaml.safe_load(Path(original).read_text(encoding='utf-8'))
    bridge = data['nav2_input_bridge']['ros__parameters']
    bridge.update(dict(zip(('reference_latitude', 'reference_longitude', 'reference_altitude'),
                           alignment['origin'])))
    bridge['goal_output_frame'] = 'odom'
    data['straight_planner']['ros__parameters']['global_frame'] = 'odom'
    with tempfile.NamedTemporaryFile(mode='w', prefix='gps_road_', suffix='.yaml', delete=False) as out:
        yaml.safe_dump(data, out, sort_keys=False)
        params = out.name
    x, y, z, yaw = alignment['map_from_enu']
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    frame = ns + '/map'
    planner_params = nav2._rewrite_params_with_namespace(
        context, TextSubstitution(text=params), LaunchConfiguration('robot_namespace'))
    return [
        SetLaunchConfiguration('params_file', params),
        SetLaunchConfiguration('gps_road_static_identity', 'false'),
        SetLaunchConfiguration('gps_road_straight_planner', 'false'),
        SetLaunchConfiguration('gps_road_area_frame', ns + '/odom'),
        LogInfo(msg=f"GPS road alignment: origin={alignment['origin']} yaw={alignment['yaw_deg']:.6f} deg "
                    f"RMS={alignment['rms']:.3f} m max={alignment['max_error']:.3f} m refs={alignment['count']}"),
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_to_odom_tf',
             namespace=ns, output='screen',
             arguments=[str(x), str(y), str(z), '0', '0', str(math.sin(yaw/2)), str(math.cos(yaw/2)),
                        frame, ns + '/odom'], parameters=[{'use_sim_time': sim}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', namespace=ns,
             output='screen', parameters=[{'yaml_filename': str(grid), 'frame_id': frame, 'use_sim_time': sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='map_lifecycle_manager',
             namespace=ns, output='screen', parameters=[{'autostart': True, 'node_names': ['map_server'], 'use_sim_time': sim}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', namespace=ns,
             output='screen', parameters=[planner_params, {'use_sim_time': sim, 'planner_plugins': ['GridBased'],
                 'GridBased.plugin': 'nav2_road_network_planner/RoadNetworkPlanner', 'GridBased.graph_file': str(graph.resolve())}]),
        Node(package='nav2_net_system', executable='net_navigator_node', name='net_navigator', namespace=ns,
             output='screen', parameters=[{'global_frame': frame, 'robot_base_frame': ns+'/base_link',
                 'follow_path_action': 'follow_path', 'compute_path_action': 'compute_path_to_pose',
                 'controller_id': 'FollowPath', 'goal_checker_id': 'general_goal_checker',
                 'require_localization_ready': True, 'localization_ready_source': 'navigation', 'use_sim_time': sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='net_lifecycle_manager',
             namespace=ns, output='screen', parameters=[{'autostart': True, 'node_names': ['planner_server', 'net_navigator'],
                                                         'use_sim_time': sim}]),
    ]


def generate_launch_description():
    robot_launch_share = get_package_share_directory("robot_launch")
    nav2_params_file = LaunchConfiguration("params_file")
    declare_params_file = DeclareLaunchArgument("params_file", default_value=os.path.join(robot_launch_share, "config", "go2w_nav2.yaml"))

    declare_robot_namespace = DeclareLaunchArgument(
        "robot_namespace",
        default_value="robot_1",
        description="Per-robot namespace (e.g. robot_a, robot_b). All topics, "
                    "TFs, action servers and lifecycle nodes live under this.",
    )
    declare_use_auto_origin = DeclareLaunchArgument(
        "use_auto_origin",
        default_value="true",
        description="Request YAML FCU origin once, then align from actual readback (false for already aligned simulation odometry).",
    )
    declare_mqtt = DeclareLaunchArgument(
        "mqtt", default_value="false",
        description="Enable MQTT task input together with the task pipeline.",
    )
    declare_address = DeclareLaunchArgument("address", default_value="tcp://127.0.0.1:1883")
    declare_mqtt_username = DeclareLaunchArgument("mqtt_username", default_value="")
    declare_mqtt_passwd = DeclareLaunchArgument("mqtt_passwd", default_value="")

    ns = LaunchConfiguration("robot_namespace")
    use_auto_origin = LaunchConfiguration("use_auto_origin")
    mqtt = LaunchConfiguration("mqtt")

    nav2_launch = GroupAction(actions=[IncludeLaunchDescription(
        ComponentSource(nav2.generate_launch_description),
        launch_arguments={
            "robot_namespace": ns,
            "params_file": nav2_params_file,
            "use_gps_deskew": "true",
            "use_gps_lio_cloud": LaunchConfiguration("use_gps_lio_cloud"),
            "use_foxglove": "false",
            "nav_cmd_vel_topic": "cmd_vel_nav_raw",
            # Sole reliable odom and TF output from the same aligned pose.
            "input_odom_topic": "mavros/odom",
            "input_odom_fallback_topic": "",
            "use_static_map_odom": LaunchConfiguration("gps_road_static_identity", default="true"),
            "use_straight_planner": LaunchConfiguration("gps_road_straight_planner", default="true"),
            "publish_base_odometry": "true",
            "rebase_gps_odom": use_auto_origin,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )])

    task_pipeline_launch = IncludeLaunchDescription(
        ComponentSource(pipeline.generate_launch_description),
        launch_arguments={
            "robot_namespace": ns,
            "patrol_nav2_params_yaml": nav2_params_file,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "mqtt": mqtt,
            "address": LaunchConfiguration("address"),
            "mqtt_username": LaunchConfiguration("mqtt_username"),
            "mqtt_passwd": LaunchConfiguration("mqtt_passwd"),
            "yolo_targets_file": LaunchConfiguration("yolo_targets_file"),
            "inspection_search_mode": LaunchConfiguration("inspection_search_mode"),
            "gps_area_enu_frame": LaunchConfiguration("gps_road_area_frame", default=""),
        }.items(),
    )

    coordination_launch = real_common.coordination(
        require_task_lease=False, require_localization_state=False,
        require_origin_ready=use_auto_origin,
        cloud_topic=PythonExpression(["'gps_lio/cloud_registered_body' if '",
                                      LaunchConfiguration("use_gps_lio_cloud"),
                                      "' == 'true' else 'livox/lidar'"]))
    twist_mux_node = real_common.twist_mux()
    remote_override_launch = real_common.remote_override()

    return LaunchDescription(
        [
            declare_robot_namespace,
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            declare_params_file,
            declare_use_auto_origin,
            DeclareLaunchArgument("use_gps_lio_cloud", default_value="false"),
            declare_mqtt,
            declare_address,
            declare_mqtt_username,
            declare_mqtt_passwd,
            DeclareLaunchArgument("yolo_targets_file", default_value=DEFAULT_TARGETS_FILE),
            DeclareLaunchArgument("inspection_search_mode", default_value="false",
                                  description="143 simulation observation: search, pause, visit and resume"),
            OpaqueFunction(function=_prepare_gps_road),
            nav2_launch,
            coordination_launch,
            task_pipeline_launch,
            twist_mux_node,
            remote_override_launch,
        ]
    )
