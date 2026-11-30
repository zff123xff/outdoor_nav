"""LiDAR-IMU mapping or saved-map localization without robot motion or TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def make_nodes(context):
    ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not ns:
        raise ValueError('robot_namespace must not be empty')
    mode = LaunchConfiguration('mode').perform(context)
    map_path = LaunchConfiguration('map_path').perform(context)
    output_dir = LaunchConfiguration('output_dir').perform(context)
    if mode == 'mapping' and not output_dir:
        raise ValueError('mapping requires output_dir')
    if mode == 'localization' and not map_path:
        raise ValueError('localization requires map_path')
    odom_frame = LaunchConfiguration('odom_frame').perform(context) or f'{ns}/lio_odom'
    body_frame = LaunchConfiguration('body_frame').perform(context) or f'{ns}/lio_body'
    map_frame = LaunchConfiguration('map_frame').perform(context) or f'{ns}/map'
    config = PathJoinSubstitution([FindPackageShare('fast_lio'), 'config', 'mid360.yaml'])
    sim_time = LaunchConfiguration('use_sim_time')
    return [
        Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio',
             namespace=ns, output='screen', arguments=['--ros-args', '--disable-stdout-logs'],
             parameters=[config, {
                 'use_sim_time': sim_time,
                 'common.odom_frame': odom_frame,
                 'common.body_frame': body_frame,
                 'common.lid_topic': 'livox/lidar',
                 'common.imu_topic': 'livox/imu',
                 'pcd_save.pcd_save_en': False,
             }]),
        Node(package='lio_backend', executable='lio_backend_node', name='lio_backend',
             namespace=ns, output='screen', parameters=[{
                 'use_sim_time': sim_time,
                 'mode': mode,
                 'map_path': map_path,
                 'output_dir': output_dir,
                 'require_grid_export': mode == 'mapping',
                 'map_frame': map_frame,
                 'odom_frame': odom_frame,
                 'odom_topic': 'Odometry',
                 'body_cloud_topic': 'cloud_registered_body',
             }]),
        Node(package='lio_backend', executable='slam_occupancy_grid_node', name='slam_occupancy_grid',
             namespace=ns, output='screen', parameters=[{
                 'use_sim_time': sim_time,
                 'cloud_topic': 'cloud_registered',
                 'odom_topic': 'Odometry',
                 'correction_topic': 'map_to_odom',
                 'map_topic': 'slam/occupancy_grid',
                 'pose_topic': 'slam/map_pose',
                 'map_frame': map_frame,
                 'require_correction': bool(map_path.strip()),
                 'resolution': LaunchConfiguration('grid_resolution'),
                 'width': LaunchConfiguration('grid_width'),
                 'height': LaunchConfiguration('grid_height'),
                 'origin_x': LaunchConfiguration('grid_origin_x'),
                 'origin_y': LaunchConfiguration('grid_origin_y'),
                 'z_min': LaunchConfiguration('grid_z_min'),
                 'z_max': LaunchConfiguration('grid_z_max'),
             }]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot_1'),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('map_frame', default_value=''),
        DeclareLaunchArgument('odom_frame', default_value=''),
        DeclareLaunchArgument('body_frame', default_value=''),
        DeclareLaunchArgument('grid_resolution', default_value='0.1'),
        DeclareLaunchArgument('grid_width', default_value='400'),
        DeclareLaunchArgument('grid_height', default_value='400'),
        DeclareLaunchArgument('grid_origin_x', default_value='-20.0'),
        DeclareLaunchArgument('grid_origin_y', default_value='-20.0'),
        DeclareLaunchArgument('grid_z_min', default_value='0.10'),
        DeclareLaunchArgument('grid_z_max', default_value='2.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=make_nodes),
    ])
