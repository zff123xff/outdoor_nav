"""MAVROS container with per-robot namespace and distinct plugin nodes."""

import os
import re
from tempfile import NamedTemporaryFile

import yaml


def _mavros_settings(namespace, fcu_url, gcs_url, external_odom_frame="LOCAL_FRD"):
    """Return scoped ROS remaps and final parameter selectors for this container."""
    if external_odom_frame not in ("LOCAL_FRD", "LOCAL_NED"):
        raise ValueError("Invalid MAVROS external odometry frame")
    ns = namespace.strip("/")
    if ns and not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", ns):
        raise ValueError("Invalid MAVROS robot namespace")
    prefix = "/" + ns if ns else ""
    node_namespace = prefix or "/"
    frame_prefix = ns + "/" if ns else ""
    base = prefix + "/mavros"

    # Scope only the three top-level nodes. Each plugin constructs its node
    # namespace from the UAS FQN, so a global __ns or __node rule would
    # override the plugin namespace/name and break YAML matching.
    remaps = [
        (name + ":__ns", node_namespace)
        for name in ("mavros_node", "mavros_router", "mavros")
    ]
    # Preserve the public navigation endpoints used by input_bridge and
    # mavros_global_rate. The global fix and sys status/rate services already
    # resolve to their expected names with the original plugin names.
    remaps.extend([
        (base + "/local_position/odom", base + "/odom"),
        (base + "/global_position/gp_origin", base + "/gp_origin"),
        (base + "/global_position/set_gp_origin", base + "/set_gp_origin"),
    ])

    overrides = {
        prefix + "/mavros_node": {
            "ros__parameters": {
                "fcu_url": fcu_url, "gcs_url": gcs_url,
                "tgt_system": 1, "tgt_component": 1,
            },
        },
        base: {"ros__parameters": {
            "fcu_protocol": "v2.0",
            # MAVROS owns only these static convention-conversion leaves.
            "map_frame_id": frame_prefix + "map",
            "odom_frame_id": frame_prefix + "odom",
            "base_link_frame_id": frame_prefix + "base_link",
        }},
        base + "/odometry": {"ros__parameters": {
            "fcu.external_odom_frame": external_odom_frame,
        }},
        base + "/local_position": {
            "ros__parameters": {
                "frame_id": frame_prefix + "odom",
                "tf.frame_id": frame_prefix + "odom",
                "tf.child_frame_id": frame_prefix + "base_link",
                # The aligned navigation bridge owns odom -> base_link.
                "tf.send": False,
            },
        },
    }
    return remaps, overrides


def _launch_mavros(context):
    from launch.actions import ExecuteProcess, OpaqueFunction, RegisterEventHandler
    from launch.event_handlers import OnShutdown
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.substitutions import ExecutableInPackage

    ns = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    remaps, overrides = _mavros_settings(
        ns, LaunchConfiguration("fcu_url").perform(context),
        LaunchConfiguration("gcs_url").perform(context),
        LaunchConfiguration("external_odom_frame").perform(context))
    config_file = LaunchConfiguration("config_yaml").perform(context)
    plugin_file = LaunchConfiguration("pluginlists_yaml").perform(context)

    # Full node selectors, last in the parameter argument list. Do not use
    # launch_ros Node(name=..., namespace=...) for this multi-node executable:
    # it emits global ROS remaps, affecting dynamically created plugins.
    # The scoped parameter document also avoids passing plugin frame settings
    # to unrelated nodes (e.g. global_position and imu).
    with NamedTemporaryFile(mode="w", prefix="outdoor_mavros_", suffix=".yaml",
                            delete=False) as params:
        yaml.safe_dump(overrides, params)
        override_file = params.name

    def cleanup(_context):
        try:
            os.unlink(override_file)
        except FileNotFoundError:
            pass
        return []

    cmd = [ExecutableInPackage(package="mavros", executable="mavros_node"),
           "--ros-args", "--params-file", config_file,
           "--params-file", plugin_file, "--params-file", override_file]
    for source, target in remaps:
        cmd.extend(["-r", source + ":=" + target])

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=cmd, name="mavros_node", output="screen"),
        Node(package="robot_launch", executable="mavros_global_rate",
             namespace=ns, output="screen"),
    ]


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    mavros_share = get_package_share_directory("mavros")
    robot_launch_share = get_package_share_directory("robot_launch")
    return LaunchDescription([
        DeclareLaunchArgument("robot_namespace", default_value="",
                              description="Robot namespace; empty selects the root namespace"),
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:230400"),
        DeclareLaunchArgument("gcs_url", default_value=""),
        DeclareLaunchArgument("external_odom_frame", default_value="LOCAL_FRD",
                              choices=["LOCAL_FRD", "LOCAL_NED"]),
        DeclareLaunchArgument("pluginlists_yaml", default_value=os.path.join(
            robot_launch_share, "config", "mavros_pluginlists.yaml")),
        DeclareLaunchArgument("config_yaml", default_value=os.path.join(
            mavros_share, "launch", "px4_config.yaml")),
        OpaqueFunction(function=_launch_mavros),
    ])
