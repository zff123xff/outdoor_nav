"""Start Go2-W, MID360, MAVROS, auxiliary LIO and optional RTSP camera independently of navigation modes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from robot_launch.bringup import mavros, gps_lio_aiding
from robot_launch.bringup.source import ComponentSource


def generate_launch_description():
    ns = LaunchConfiguration('robot_namespace')
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('use_go2w_driver', default_value='true'),
        DeclareLaunchArgument('use_mid360', default_value='true'),
        DeclareLaunchArgument('use_mavros', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_lio_velocity_aiding', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('robot_launch'), 'config', 'go2w_nav2.yaml']),
            description='Shared physical mount/navigation YAML; use the same mounts in Operator.'),
        DeclareLaunchArgument('fcu_url', default_value='/dev/ttyACM0:230400'),
        DeclareLaunchArgument('external_odom_frame', default_value='LOCAL_NED',
                              choices=['LOCAL_NED', 'LOCAL_FRD']),
        DeclareLaunchArgument('use_rtsp_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_camera_preview', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_params_file', default_value=PathJoinSubstitution([
            FindPackageShare('rtsp_camera_ros2'), 'config', 'camera.yaml']),
            description='RTSP camera parameter YAML.'),
        # Keep the camera include in its own launch-configuration scope. In
        # particular, its parameter-file argument must never shadow the
        # hardware-level params_file used by gps_lio_aiding.compose().
        GroupAction(
            scoped=True,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('rtsp_camera_ros2'), 'launch', 'rtsp_camera.launch.py'])),
                launch_arguments={'namespace': ns,
                                  'camera_params_file': LaunchConfiguration('camera_params_file'),
                                  'use_preview': LaunchConfiguration('use_camera_preview')}.items(),
            )],
            condition=IfCondition(LaunchConfiguration('use_rtsp_camera'))),
        IncludeLaunchDescription(
            ComponentSource(mavros.generate_launch_description),
            launch_arguments={'robot_namespace': ns, 'fcu_url': LaunchConfiguration('fcu_url'),
                              'external_odom_frame': LaunchConfiguration('external_odom_frame')}.items(),
            condition=IfCondition(LaunchConfiguration('use_mavros'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('go2w_driver'), 'launch', 'go2w_driver.launch.py'])),
            launch_arguments={'robot_namespace': ns}.items(),
            condition=IfCondition(LaunchConfiguration('use_go2w_driver'))),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', namespace=ns, output='screen',
             parameters=[{
                 'xfer_format': 0, 'multi_topic': 0, 'data_src': 0,
                 'publish_freq': 10.0, 'output_data_type': 0,
                 'frame_id': [ns, TextSubstitution(text='/livox_frame')],
                 'imu_frame_id': [ns, TextSubstitution(text='/imu_link')],
                 'lvx_file_path': '/home/livox/livox_test.lvx',
                 'user_config_path': PathJoinSubstitution([
                     FindPackageShare('livox_ros_driver2'), 'config', 'MID360_config.json']),
                 'cmdline_input_bd_code': 'livox0000000001',
             }], condition=IfCondition(LaunchConfiguration('use_mid360'))),
        OpaqueFunction(function=gps_lio_aiding.compose),
    ])
