"""Go2W Nav2 stack: nav2_input_bridge + controller_server + straight_planner + Livox MID360."""

import os
import math
import re
from tempfile import NamedTemporaryFile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, TextSubstitution, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from robot_launch.bringup.tf_extrinsics import read_mounts


# Param names whose values are TF frame_ids. TF frame strings are literal —
# ROS 2 never namespace-prefixes them, and tf2 REJECTS frame ids that start
# with '/' in canTransform/lookupTransform (the slash is only stripped when
# broadcasting, so lookups must use the slash-less form). A bare value like
# `map` must therefore be rewritten to {robot_namespace}/map, otherwise the
# costmap/planner look up `map`/`base_link` in a TF tree that only contains
# robot_a/map etc.
FRAME_PARAM_NAMES = {"global_frame", "robot_base_frame", "goal_output_frame", "height_reference_frame",
                     "visualization_ground_reference_frame", "self_crop_frame"}


def _rewrite_param_value(param_name, value, prefix):
    """Namespace the VALUE of a param where the value is not resolved by ROS.

    - TF frame params (see FRAME_PARAM_NAMES): bare values get the {ns}/
      prefix WITHOUT a leading slash (tf2 rejects "/robot_a/map" in lookups;
      only "robot_a/map" works). Absolute values are left alone.
    - Root-level topic values starting with /livox/: the Livox driver is
      launched inside /{ns}/ (see mid360_driver below), so its topics move
      from /livox/lidar to /{ns}/livox/lidar and every consumer must follow.
      Topics keep their leading slash — absolute topic names are correct.
    - Everything else (relative topic names etc.) is left untouched: relative
      topics are namespace-resolved by ROS itself.
    """
    if not isinstance(value, str) or not value:
        return value
    if value.startswith("/"):
        if value.startswith("/livox/"):
            return prefix + value
        return value
    if param_name.endswith('static_layer.map_topic'):
        # Costmap2DROS lives under /<robot>/global_costmap; a relative
        # "map" would resolve there instead of the map_server's /<robot>/map.
        return prefix + '/' + value
    if param_name.rsplit('.', 1)[-1] in FRAME_PARAM_NAMES:
        return prefix.lstrip("/") + "/" + value
    return value


def _rewrite_params_values(node, prefix, dotted=""):
    """Recursively rewrite param values; `dotted` tracks the param name path
    (reset at `ros__parameters`, which is not part of the param name)."""
    if isinstance(node, dict):
        out = {}
        for key, value in node.items():
            if key == "ros__parameters":
                out[key] = _rewrite_params_values(value, prefix, "")
            else:
                child_dotted = f"{dotted}.{key}" if dotted else key
                out[key] = _rewrite_params_values(value, prefix, child_dotted)
        return out
    return _rewrite_param_value(dotted, node, prefix)


def _rewrite_params_with_namespace(context, params_path_sub, ns_sub):
    """Rewrite a YAML params file so each top-level node key is prefixed
    with the namespace.

    ROS 2 launch generates per-Node override files whose top-level key is the
    full `/<ns>/<node>` path (see launch_ros/actions/node.py —
    `_create_params_file_from_dict`). User-authored YAML files normally use
    the bare node name, which doesn't match the per-Node override key, so
    every `declare_parameter(...)` in user code falls back to its C++ default
    (e.g. `node_names` triggers ParameterUninitializedException, and
    `reference_latitude` stays 0). This helper rewrites the YAML so both
    styles converge on the namespaced form, matching what launch already does.

    It also namespaces the VALUES of TF-frame params and of root-level
    /livox/ topics (see _rewrite_param_value) so the local_costmap and the
    planner see robot_a/map / robot_a/base_link / robot_a/livox/lidar instead
    of the bare single-robot names.

    Returns the path to the rewritten file. The caller doesn't need to clean
    it up — the OS reclaims the temp file on reboot.
    """
    src = params_path_sub.perform(context)
    with open(src, "r") as f:
        data = yaml.safe_load(f) or {}
    # Costmap subnodes load their own YAML; a parent-node override is not enough.
    use_clock = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    def rewrite_clock(value):
        if isinstance(value, dict):
            result = {}
            for key, child in value.items():
                if isinstance(child, dict) and 'ros__parameters' in child and child['ros__parameters'] is None:
                    continue
                result[key] = rewrite_clock(child)
                if key == 'ros__parameters' and isinstance(result[key], dict):
                    result[key]['use_sim_time'] = use_clock
            return result
        if isinstance(value, list):
            return [rewrite_clock(child) for child in value]
        return value
    data = rewrite_clock(data)
    ns_str = ns_sub.perform(context) if ns_sub is not None else ""
    prefix = "/" + ns_str.lstrip("/") if ns_str else ""
    rewritten = {}
    for key, value in data.items():
        new_key = f"{prefix}/{key}" if prefix and not key.startswith("/") else key
        value = _rewrite_params_values(value, prefix) if prefix else value
        _flatten_node_selectors(new_key, value, rewritten)
    tmp = NamedTemporaryFile(mode="w", prefix="nav2_params_", suffix=".yaml", delete=False)
    yaml.dump(rewritten, tmp, default_flow_style=False)
    tmp.close()
    return tmp.name


def _flatten_node_selectors(node_path, value, output):
    """Write nested ROS parameter node selectors as complete node paths.

    Nav2 costmaps are declared in YAML as ``local_costmap: local_costmap:
    ros__parameters: ...``. The inner selector names the Costmap2DROS node
    created by controller_server, so it must match the complete FQN
    (``/<robot_namespace>/local_costmap/local_costmap``). Keeping the
    selectors nested can make launch_ros associate the parameters only with
    the parent selector, leaving the costmap's frame parameters at defaults.
    """
    if not isinstance(value, dict):
        output[node_path] = value
        return

    params = value.get("ros__parameters")
    if isinstance(params, dict):
        output[node_path] = {"ros__parameters": params}

    for key, child in value.items():
        if key == "ros__parameters":
            continue
        child_path = f"{node_path}/{key}"
        _flatten_node_selectors(child_path, child, output)


def _make_namespaced_params(context, *args, **kwargs):
    """OpaqueFunction entry point: produce a namespaced params-file path and
    inject it back into launch_configurations as ``params_file``.
    """
    rewritten = _rewrite_params_with_namespace(
        context,
        LaunchConfiguration("params_file"),
        LaunchConfiguration("robot_namespace"),
    )
    return [SetLaunchConfiguration("params_file", rewritten)]


def _lidar_transform(context):
    """Publish the mount supplied by the active navigation YAML."""
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    path = LaunchConfiguration('params_file').perform(context)
    mounts = read_mounts(path, namespace)
    xyz = [str(value) for value in mounts['lidar_xyz']]
    rpy = [str(value) for value in mounts['lidar_rpy']]
    imu_xyz = [str(value) for value in mounts['imu_xyz']]
    imu_rpy = [str(value) for value in mounts['imu_rpy']]
    prefix = namespace+'/' if namespace else ''
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='base_link_to_lidar_tf', namespace=namespace,
             arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                        '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                        '--frame-id', prefix+'base_link', '--child-frame-id', prefix+'livox_frame'],
             parameters=[sim_time], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='lidar_to_imu_tf', namespace=namespace,
             arguments=['--x', imu_xyz[0], '--y', imu_xyz[1], '--z', imu_xyz[2],
                        '--roll', imu_rpy[0], '--pitch', imu_rpy[1], '--yaw', imu_rpy[2],
                        '--frame-id', prefix+'livox_frame', '--child-frame-id', prefix+'imu_link'],
             parameters=[sim_time], output='screen'),
    ]


def _camera_transform(context):
    """Optional camera optical-frame mount, shared by real and external bringup."""
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    path = LaunchConfiguration('params_file').perform(context)
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    key = '/'+namespace+'/camera_mount' if namespace else 'camera_mount'
    section = data.get(key, data.get('camera_mount', {}))
    if not isinstance(section, dict):
        raise RuntimeError(f'{path}: camera_mount must be a mapping')
    mount = section.get('ros__parameters', {})
    if not isinstance(mount, dict):
        raise RuntimeError(f'{path}: camera_mount.ros__parameters must be a mapping')
    enabled = mount.get('enabled', False)
    if not isinstance(enabled, bool):
        raise RuntimeError(f'{path}: camera_mount.enabled must be boolean')
    if not enabled:
        return []

    def vector(name):
        raw = mount.get(name)
        if not isinstance(raw, list) or len(raw) != 3:
            raise RuntimeError(f'{path}: camera_mount.{name} must contain three numbers')
        if any(isinstance(value, bool) or not isinstance(value, (int, float))
               or not math.isfinite(value) for value in raw):
            raise RuntimeError(f'{path}: camera_mount.{name} must contain finite numbers')
        return [str(value) for value in raw]

    def frame(name, default):
        value = mount.get(name, default)
        if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', value):
            raise RuntimeError(f'{path}: camera_mount.{name} must be a nonempty TF frame without leading slash')
        if namespace and not value.startswith(namespace+'/'):
            value = namespace+'/'+value
        return value

    xyz, rpy = vector('xyz'), vector('rpy')
    parent = frame('parent_frame', 'base_link')
    child = frame('child_frame', 'front_camera_optical_frame')
    if parent == child:
        raise RuntimeError(f'{path}: camera_mount parent_frame and child_frame must differ')
    return [Node(package='tf2_ros', executable='static_transform_publisher',
                 name='base_link_to_camera_tf', namespace=namespace,
                 arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                            '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                            '--frame-id', parent, '--child-frame-id', child],
                 parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
                 output='screen')]


def generate_launch_description():
    pkg_share = get_package_share_directory("robot_launch")
    default_params = os.path.join(pkg_share, "config", "go2w_nav2.yaml")

    # Resolve only when the real driver is enabled (HIL needs no Livox package).
    mid360_config = PathJoinSubstitution([
        FindPackageShare("livox_ros_driver2"), "config", "MID360_config.json"
    ])

    declare_robot_namespace = DeclareLaunchArgument(
        "robot_namespace",
        default_value="robot",
        description="Namespace for this robot instance. All TF frames and topics "
                    "are namespaced under this prefix.",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Real vehicle: false. Simulation: pass use_sim_time:=true and run /clock.",
    )
    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Nav2 + nav2_input_bridge multi-node YAML (go2w_nav2.yaml).",
    )
    declare_use_mid360 = DeclareLaunchArgument(
        "use_mid360",
        default_value="true",
        description="Launch Livox MID360 driver (namespaced under /{robot_namespace}/).",
    )
    declare_nav_cmd_vel_topic = DeclareLaunchArgument(
        "nav_cmd_vel_topic", default_value="cmd_vel_nav",
        description="Controller output topic; real modes use cmd_vel_nav_raw before the safety gate.",
    )
    declare_static_map_odom = DeclareLaunchArgument('use_static_map_odom', default_value='true')
    declare_input_bridge = DeclareLaunchArgument('use_nav2_input_bridge', default_value='true')
    declare_straight_planner = DeclareLaunchArgument('use_straight_planner', default_value='true')
    declare_odom_topic = DeclareLaunchArgument('odom_topic', default_value='odom')
    declare_input_odom_topic = DeclareLaunchArgument('input_odom_topic', default_value='mavros/odom')
    declare_input_odom_fallback_topic = DeclareLaunchArgument('input_odom_fallback_topic', default_value='odom')
    declare_publish_base_odometry = DeclareLaunchArgument(
        'publish_base_odometry', default_value='false',
        description='Publish selected input odometry relayed in base_link coordinates.')
    declare_use_foxglove = DeclareLaunchArgument(
        "use_foxglove",
        default_value="true",
        description="Start foxglove_bridge for Foxglove Studio.",
    )

    ns = LaunchConfiguration("robot_namespace")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    use_mid360 = LaunchConfiguration("use_mid360")
    use_foxglove = LaunchConfiguration("use_foxglove")

    sim_time_param = {"use_sim_time": use_sim_time}

    # Livox MID360 driver. Launched DIRECTLY (not via the vendored
    # msg_MID360_launch.py) so it runs inside the per-robot namespace: the
    # pointcloud moves from /livox/lidar to /{ns}/livox/lidar and its frame_id
    # becomes robot_a/livox_frame (slash-less) — matching the static
    # base_link->livox_frame TF below. Without this, the obstacle layer's
    # pointcloud transform fails ("livox_frame" not in the TF tree) and the
    # costmap never sees obstacles.
    mid360_driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        namespace=ns,
        output="screen",
        parameters=[
            {
                "xfer_format": 0,          # 0-PointCloud2(PointXYZRTL)
                "multi_topic": 0,          # 0-All LiDARs share the same topic
                "data_src": 0,             # 0-lidar
                "publish_freq": 10.0,
                "output_data_type": 0,
                "frame_id": [ns, TextSubstitution(text='/livox_frame')],
                "imu_frame_id": [ns, TextSubstitution(text='/imu_link')],
                "lvx_file_path": "/home/livox/livox_test.lvx",
                "user_config_path": mid360_config,
                "cmdline_input_bd_code": "livox0000000001",
            },
        ],
        condition=IfCondition(use_mid360),
    )

    static_tf_base_lidar = OpaqueFunction(function=_lidar_transform)
    static_tf_base_camera = OpaqueFunction(function=_camera_transform)

    # GPS-mode map -> odom identity TF. LIO mode disables this and owns the
    # dynamic correction through map_to_odom_tf_adapter.
    static_tf_map_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_odom_tf",
        namespace=ns,
        arguments=[
            "0", "0", "0",
            "0", "0", "0", "1",
            [ns, TextSubstitution(text='/map')],
            [ns, TextSubstitution(text='/odom')],
        ],
        parameters=[params_file, sim_time_param],
        output="screen",
        condition=IfCondition(LaunchConfiguration('use_static_map_odom')),
    )

    input_bridge_node = Node(
        package="nav2_input_bridge",
        executable="input_bridge_node",
        name="nav2_input_bridge",
        namespace=ns,
        output="screen",
        parameters=[
            params_file,
            sim_time_param,
            # GPS-converted goal PoseStamped header.frame_id must match the
            # namespaced map frame so straight_planner can transform it.
            # TF frame_id is a literal string (no ROS namespace prefixing),
            # so we construct the slash-less {robot_namespace}/map here
            # rather than passing a relative name (tf2 rejects leading '/').
            {
                "goal_output_frame": [ns, TextSubstitution(text='/map')],
                "local_odom_topic": LaunchConfiguration('input_odom_topic'),
                "local_odom_fallback_topic": LaunchConfiguration('input_odom_fallback_topic'),
                "publish_base_odometry": ParameterValue(
                    LaunchConfiguration('publish_base_odometry'), value_type=bool),
            },
        ],
        condition=IfCondition(LaunchConfiguration('use_nav2_input_bridge')),
    )

    controller_server_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        namespace=ns,
        output="screen",
        parameters=[
            params_file,
            sim_time_param,
            {
                # odom_topic is a topic name; ROS does prefix it with the
                # controller_server's namespace /{ns}/, so a RELATIVE name
                # resolves to /{ns}/odom (RELIABLE, from mavros_odom_relay).
                # Costmap2DROS spawns its own sub-node
                # (/robot_a/local_costmap/local_costmap) and reads its frames
                # from the (rewritten) params file, where
                # _rewrite_params_with_namespace prefixes them to robot_a/map
                # and robot_a/base_link. Dotted keys on THIS node never reach
                # that sub-node, so they must not be set here.
                "odom_topic": LaunchConfiguration('odom_topic'),
            },
        ],
        remappings=[
            # Real modes route through navigation_velocity_gate before twist_mux.
            ("cmd_vel", LaunchConfiguration("nav_cmd_vel_topic")),
        ],
    )

    straight_planner_node = Node(
        package="nav2_straight_planner",
        executable="straight_planner_node",
        name="straight_planner",
        namespace=ns,
        output="screen",
        parameters=[
            params_file,
            sim_time_param,
            {
                # TF frame_ids — slash-less, with explicit namespace prefix
                # (tf2 rejects leading '/' in lookups).
                "global_frame": [ns, TextSubstitution(text='/map')],
                "robot_base_frame": [ns, TextSubstitution(text='/base_link')],
                # controller_server creates the action under the relative name
                # "follow_path", which resolves to /{ns}/follow_path inside
                # this namespace.
                "follow_path_action": "follow_path",
            },
        ],
        remappings=[
            # Subscribe to relative "goal_pose" so it resolves to /{ns}/goal_pose.
            ("goal_pose", "goal_pose"),
        ],
        condition=IfCondition(LaunchConfiguration('use_straight_planner')),
    )

    # foxglove_bridge for Foxglove Studio. Stays at the ROOT namespace; the
    # topic_whitelist is built per-robot from the launch namespace, so only
    # /{robot_namespace}/... topics are forwarded (same set as the previous
    # single-robot whitelist, just namespaced).
    #
    # IMPORTANT: the whitelist must be a LIST OF LISTS OF SUBSTITUTIONS, e.g.
    # [TextSubstitution("^/"), ns, TextSubstitution("/tf$")]. launch_ros
    # evaluates that shape into a string_array at runtime. Do NOT use an
    # f-string on `ns` (it serializes the LaunchConfiguration object, not its
    # value), and do NOT pass an empty [] (humble launch_ros normalizes an
    # empty list to () and raises "Expected 'value' ... but got '()'").
    #
    # NOTE: the regex must start with "^/" — foxglove matches against the
    # fully-qualified topic name INCLUDING its leading slash (e.g. the odom
    # topic is "/robot_a/odom"), so "^robot_a/odom$" (missing the slash)
    # matches NOTHING and the bridge silently forwards no topics.
    # (Exception: /tf and /tf_static stay at ROOT — see topic_whitelist.)
    def _wl(pattern):
        return [TextSubstitution(text='^/'), ns, TextSubstitution(text=pattern)]

    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[
            {
                "port": 8765,
                "address": "0.0.0.0",
                "topic_whitelist": [
                    # /tf and /tf_static are published on the ROOT topics:
                    # tf2_ros broadcasters hardcode the ABSOLUTE topic name
                    # ("/tf", "/tf_static"), independent of the node
                    # namespace — only the FRAMES inside are per-robot
                    # (robot_a/map, robot_a/odom, ...). So these two must be
                    # whitelisted at root ("^/tf$"), NOT under /{ns}/.
                    # Namespacing them (as my earlier ^/robot_a/ version did)
                    # matches nothing and foxglove silently gets no TF at all.
                    "^/tf$",
                    "^/tf_static$",
                    _wl('/odom$'),
                    _wl('/local_costmap/costmap$'),
                    _wl('/global_path
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/plan
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/teb_global_plan
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/teb_local_plan
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/teb_poses
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/teb_markers
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/teb_feedback
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
),
                    _wl('/goal_pose$'),
                    _wl('/cmd_vel$'),
                ],
                "service_whitelist": ["(?!)"],
                "client_topic_whitelist": ["(?!)"],
                "param_whitelist": ["(?!)"],
                "capabilities": ["connectionGraph"],
                "tls": False,
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    def _lifecycle_manager(context):
        names = ['controller_server']
        if LaunchConfiguration('use_straight_planner').perform(context).lower() == 'true':
            names.append('straight_planner')
        return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', namespace=ns, output='screen',
                     parameters=[params_file, sim_time_param, {'node_names': names}])]

    return LaunchDescription(
        [
            declare_robot_namespace,
            declare_use_sim_time,
            declare_params_file,
            declare_use_mid360,
            declare_use_foxglove,
            declare_nav_cmd_vel_topic,
            declare_static_map_odom,
            declare_input_bridge,
            declare_straight_planner,
            declare_odom_topic,
            declare_input_odom_topic,
            declare_input_odom_fallback_topic,
            declare_publish_base_odometry,
            # Rewrite params_file so each top-level key carries the
            # /{robot_namespace}/ prefix that matches the per-Node override
            # files generated by launch_ros. Without this, lifecycle_manager
            # reports `node_names` as uninitialized and nav2_input_bridge
            # falls back to lat=0/lon=0 because the YAML top-level keys
            # (`lifecycle_manager_navigation`, `nav2_input_bridge`) don't
            # match the namespaced keys launch uses.
            OpaqueFunction(function=_make_namespaced_params),
            mid360_driver,
            static_tf_base_lidar,
            static_tf_base_camera,
            static_tf_map_odom,
            input_bridge_node,
            controller_server_node,
            straight_planner_node,
            OpaqueFunction(function=_lifecycle_manager),
            foxglove_bridge_node,
        ]
    )
