"""Hardware-owned auxiliary LIO; no TF or navigation pose ownership."""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import RaiseError, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from robot_launch.bringup.tf_extrinsics import read_mounts, read_lio_velocity_parameters


def auxiliary_lio_exited(event, context):
    # An explicit launch shutdown (including systemctl stop) is not a fault.
    if context.is_shutdown or event.returncode == 0:
        return []
    # Shutdown alone can return success from ros2 launch. RaiseError makes
    # LaunchService shut down its children and report a nonzero exit instead.
    return [RaiseError(msg=f'fast_lio_gps exited with code {event.returncode}; hardware restart required')]


def compose(context):
    if LaunchConfiguration('enable_lio_velocity_aiding').perform(context).lower() != 'true':
        return []
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    yaml = LaunchConfiguration('params_file').perform(context).strip()
    if not yaml:
        yaml = os.path.join(
            get_package_share_directory('robot_launch'), 'config', 'go2w_nav2.yaml')
    if not os.path.isfile(yaml):
        raise RuntimeError(f'Hardware mount YAML does not exist: {yaml!r}')
    mounts = read_mounts(yaml, ns)
    # This private algorithm coordinate label is not broadcast in the TF tree.
    # No consumer of the navigation Odometry topic can see this estimate.
    auxiliary_lio = Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio_gps',
             namespace=ns, output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('fast_lio'), 'config', 'mid360.yaml']), {
                 'common.odom_frame': ns + '/gps_lio_internal',
                 'common.body_frame': ns + '/imu_link',
                 'common.lid_topic': 'livox/lidar',
                 'common.imu_topic': 'livox/imu',
                 'mapping.extrinsic_est_en': False,
                 'mapping.extrinsic_T': mounts['fastlio_extrinsic_T'],
                 'mapping.extrinsic_R': mounts['fastlio_extrinsic_R'],
                 'initialization.base_imu_T': mounts['base_imu_T'],
                 'initialization.base_imu_R': mounts['base_imu_R'],
                 'pcd_save.pcd_save_en': False,
                 'publish.path_en': False,
                 'publish.imu_propagation_seed': True,
                 'publish.scan_publish_en': False,
                 'publish.scan_bodyframe_pub_en': True,
                 'publish.body_without_world': True,
                 'publish.effect_map_en': False,
                 'publish.map_en': False,
                 'scheduler.async_preview_publish': False,
                 'scheduler.async_body_publish': True,
                 'runtime_pos_log_enable': False,
             }], remappings=[('Odometry', 'gps_lio/odometry')] + [
                 (topic, 'gps_lio/' + topic) for topic in (
                     'imu_propagation_seed', 'cloud_registered', 'cloud_registered_body', 'cloud_effected',
                     'Laser_map', 'path', 'lio_frame_diagnostics', 'map_save')])
    return [
        RegisterEventHandler(OnProcessExit(target_action=auxiliary_lio, on_exit=auxiliary_lio_exited)),
        auxiliary_lio,
        # Do not pass the complete navigation YAML to rclpy. It contains
        # YAML anchors/aliases for shared Nav2 controller settings, which
        # PyYAML accepts but the ROS parameter-file parser rejects. Extract
        # the bridge's own settings and supply a plain parameter dictionary.
        Node(package='robot_launch', executable='lio_velocity_bridge', name='lio_velocity_bridge',
             namespace=ns, output='screen', parameters=[{
                 **read_lio_velocity_parameters(yaml, ns),
                 'base_imu_R': mounts['base_imu_R'],
                 'base_imu_T': mounts['base_imu_T'],
             }]),
    ]
