"""Existing point-mode composition, including the legacy primitive pipeline.

Selected lazily by real.launch.py; indoor and road modes never include it.
"""
from robot_launch.bringup.source import ComponentSource
from robot_launch.bringup import mavros, nav2, pipeline, real_common


import os

import yaml
from yolo_detector.targets import DEFAULT_TARGETS_FILE
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_ref_from_yaml(yaml_path):
    """Load reference lat/lon/alt from nav2_input_bridge params."""
    with open(yaml_path, "r") as f:
        params = yaml.safe_load(f)
    bridge = params.get("nav2_input_bridge", {}).get("ros__parameters", {})
    return (
        bridge.get("reference_latitude", 30.8135718),
        bridge.get("reference_longitude", 120.8338169),
        bridge.get("reference_altitude", 12.318126322268082),
    )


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
        description="Set and verify the PX4 origin from the navigation reference at GPS startup.",
    )
    declare_fcu_url = DeclareLaunchArgument(
        "fcu_url",
        default_value="/dev/ttyACM0:230400",
        description="MAVROS FCU URL.",
    )
    declare_use_mid360 = DeclareLaunchArgument(
        "use_mid360",
        default_value="true",
        description="Launch Livox MID360 driver.",
    )
    declare_use_foxglove = DeclareLaunchArgument(
        "use_foxglove",
        default_value="true",
        description="Start foxglove_bridge for Foxglove Studio.",
    )
    declare_use_go2w_driver = DeclareLaunchArgument(
        "use_go2w_driver",
        default_value="true",
        description="Launch go2w_driver (connects to the real dog). Set false "
                    "for HIL simulation — the simulator consumes /{ns}/cmd_vel "
                    "directly.",
    )
    declare_use_mavros = DeclareLaunchArgument(
        "use_mavros",
        default_value="false",
        description="Launch mavros (connects to the real FCU). Set false for "
                    "HIL simulation — the simulator publishes "
                    "/{ns}/mavros/odom itself.",
    )
    declare_mqtt = DeclareLaunchArgument(
        "mqtt", default_value="false",
        description="Enable MQTT task input together with the task pipeline.",
    )
    declare_address = DeclareLaunchArgument("address", default_value="tcp://127.0.0.1:1883")
    declare_mqtt_username = DeclareLaunchArgument("mqtt_username", default_value="")
    declare_mqtt_passwd = DeclareLaunchArgument("mqtt_passwd", default_value="")

    ns = LaunchConfiguration("robot_namespace")
    fcu_url = LaunchConfiguration("fcu_url")
    use_auto_origin = LaunchConfiguration("use_auto_origin")
    use_mid360 = LaunchConfiguration("use_mid360")
    use_foxglove = LaunchConfiguration("use_foxglove")
    use_go2w_driver = LaunchConfiguration("use_go2w_driver")
    use_mavros = LaunchConfiguration("use_mavros")
    mqtt = LaunchConfiguration("mqtt")

    go2w_driver_launch = real_common.go2w_driver()

    mavros_pluginlists_yaml = os.path.join(robot_launch_share, "config", "mavros_pluginlists.yaml")

    mavros_launch = IncludeLaunchDescription(
        ComponentSource(mavros.generate_launch_description),
        launch_arguments={
            "robot_namespace": ns,
            "fcu_url": fcu_url,
            "pluginlists_yaml": mavros_pluginlists_yaml,
        }.items(),
        # Skipped in HIL simulation: the simulator publishes /{ns}/mavros/odom
        # (and optionally the mavros global topics) itself.
        condition=IfCondition(use_mavros),
    )

    # odom QoS relay: mavros publishes /{ns}/mavros/odom (the local_position
    # plugin's ~/odom) as BEST_EFFORT, but Nav2 controller_server subscribes
    # RELIABLE -> nothing gets through. This relay bridges the two QoS regimes
    # by re-publishing to /{ns}/odom (RELIABLE).
    odom_relay_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("mavros_odom_relay"),
                "launch",
                "mavros_odom_relay.launch.py",
            )
        ),
        launch_arguments={"robot_namespace": ns}.items(),
    )

    nav2_launch = GroupAction(actions=[IncludeLaunchDescription(
        ComponentSource(nav2.generate_launch_description),
        launch_arguments={
            "robot_namespace": ns,
            "params_file": nav2_params_file,
            "use_mid360": use_mid360,
            "use_foxglove": use_foxglove,
            "nav_cmd_vel_topic": "cmd_vel_nav_raw",
            # GPS mode explicitly consumes MAVROS local odometry. The relay
            # remains available to Nav2 consumers but is not a second input
            # source for this bridge.
            "input_odom_topic": "mavros/odom",
            "input_odom_fallback_topic": "",
            "use_static_map_odom": "true",
            "publish_base_odometry": "true",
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
        }.items(),
    )

    coordination_launch = real_common.coordination(
        require_task_lease=False, require_localization_state=False,
        require_gps_health=True, require_origin_ready=use_auto_origin,
        require_explicit_rearm=True)
    twist_mux_node = real_common.twist_mux()
    remote_override_launch = real_common.remote_override()

    def auto_origin(context):
        ref_lat, ref_lon, ref_alt = load_ref_from_yaml(nav2_params_file.perform(context))
        return [Node(
            package="robot_launch",
            executable="auto_set_gp_origin",
            name="auto_set_gp_origin",
            namespace=ns,
            output="screen",
            parameters=[
                {
                    "latitude": ref_lat,
                    "longitude": ref_lon,
                    "altitude": ref_alt,
                    "startup_delay_s": 10.0,
                    "verify_tolerance_deg": 1e-6,
                    "max_retries": 3,
                    "verify_timeout_s": 5.0,
                    # MAVROS node lives at /{ns}/mavros. The node builds topic
                    # paths from mavros_ns and publishes to BOTH /{ns}/mavros/
                    # set_gp_origin and /{ns}/mavros/global_position/set_gp_origin
                    # (the allowlist loading drops the global_position/ prefix).
                    "mavros_ns": ns,
                }
            ],
            # MAVROS is normally already running in the hardware stack.
            # Disable origin writes in simulation (use_auto_origin:=false).
            condition=IfCondition(use_auto_origin),
        )]

    auto_set_origin_node = OpaqueFunction(function=auto_origin, condition=IfCondition(use_auto_origin))

    return LaunchDescription(
        [
            declare_robot_namespace,
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            declare_params_file,
            declare_use_auto_origin,
            declare_fcu_url,
            declare_use_mid360,
            declare_use_foxglove,
            declare_use_go2w_driver,
            declare_use_mavros,
            declare_mqtt,
            declare_address,
            declare_mqtt_username,
            declare_mqtt_passwd,
            DeclareLaunchArgument("yolo_targets_file", default_value=DEFAULT_TARGETS_FILE),
            DeclareLaunchArgument("inspection_search_mode", default_value="false",
                                  description="143 simulation observation: search, pause, visit and resume"),
            go2w_driver_launch,
            mavros_launch,
            odom_relay_launch,
            nav2_launch,
            coordination_launch,
            task_pipeline_launch,
            twist_mux_node,
            remote_override_launch,
            auto_set_origin_node,
        ]
    )
