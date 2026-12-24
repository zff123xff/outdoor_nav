import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def compose(context):
    params = LaunchConfiguration("camera_params_file").perform(context).strip()
    if not params:
        params = os.path.join(
            get_package_share_directory("rtsp_camera_ros2"), "config", "camera.yaml"
        )
    if not os.path.isfile(params):
        raise RuntimeError(f"RTSP camera parameter YAML does not exist: {params!r}")

    ns = LaunchConfiguration("namespace")
    return [
        Node(
            package="rtsp_camera_ros2",
            executable="rtsp_camera_node",
            name="rtsp_camera_node", namespace=ns,
            parameters=[params], output="screen",
        ),
        Node(
            package="rtsp_camera_ros2",
            executable="rtsp_camera_preview.py",
            name="rtsp_camera_preview", namespace=ns,
            parameters=[params], output="screen",
            condition=IfCondition(LaunchConfiguration("use_preview")),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=""),
        # Deliberately not named params_file: the parent hardware launch owns
        # params_file for go2w_nav2.yaml and auxiliary LIO mount extraction.
        DeclareLaunchArgument("camera_params_file", default_value=""),
        DeclareLaunchArgument("use_preview", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=compose),
    ])
