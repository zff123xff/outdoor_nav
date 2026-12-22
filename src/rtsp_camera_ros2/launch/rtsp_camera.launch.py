from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def compose(context):
    params = LaunchConfiguration("params_file").perform(context)
    if not params:
        params = PathJoinSubstitution([
            FindPackageShare("rtsp_camera_ros2"), "config", "camera.yaml"
        ]).perform(context)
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
        DeclareLaunchArgument("params_file", default_value=""),
        DeclareLaunchArgument("use_preview", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=compose),
    ])
