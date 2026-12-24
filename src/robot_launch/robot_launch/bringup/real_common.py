"""Reusable physical motion components; constructing these does not launch LIO."""
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def go2w_driver():
    # Lazy package resolution allows external-driver/HIL configurations.
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('go2w_driver'), 'launch', 'go2w_driver.launch.py'])),
        launch_arguments={'robot_namespace': LaunchConfiguration('robot_namespace')}.items(),
        condition=IfCondition(LaunchConfiguration('use_go2w_driver')),
    )


def twist_mux():
    return Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        namespace=LaunchConfiguration('robot_namespace'),
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                     'topics': {
            'nav': {'topic': 'cmd_vel_nav', 'timeout': 0.5, 'priority': 10},
            'remote': {'topic': 'cmd_vel_remote', 'timeout': 0.5, 'priority': 20},
        }}],
        remappings=[('cmd_vel_out', 'cmd_vel')],
    )


def remote_override():
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('remote_override'), 'launch', 'remote_override.launch.py'])),
        launch_arguments={'robot_namespace': LaunchConfiguration('robot_namespace')}.items(),
    )


def coordination(require_task_lease=True, require_localization_state=True,
                  require_gps_health=False, require_origin_ready=False,
                  require_explicit_rearm=False, cloud_topic='livox/lidar'):
    """Include the implemented coordination package in future LIO mode factories."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav_coordination'), 'launch', 'coordination.launch.py'])),
        launch_arguments={
            'robot_namespace': LaunchConfiguration('robot_namespace'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'nav_mode': LaunchConfiguration('nav_mode'),
            'cloud_topic': cloud_topic,
            'use_task_coordinator': str(require_task_lease).lower(),
            'require_task_lease': str(require_task_lease).lower(),
            'require_localization_state': str(require_localization_state).lower(),
            'require_gps_health': str(require_gps_health).lower(),
            'require_origin_ready': (
                str(require_origin_ready).lower()
                if isinstance(require_origin_ready, bool)
                else require_origin_ready
            ),
            'require_explicit_rearm': str(require_explicit_rearm).lower(),
        }.items(),
    )
