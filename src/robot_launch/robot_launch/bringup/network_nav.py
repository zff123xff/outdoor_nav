"""Shared PCD navigation for LiDAR-only and GPS+LiDAR fusion."""
import os
import shutil
import subprocess
import tempfile
import yaml
from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from robot_launch.bringup import nav2, real_common, pipeline
from robot_launch.bringup.source import ComponentSource
from robot_launch.bringup.tf_extrinsics import read_mounts
from robot_launch.pcd_grid_cache import prepare_pcd_grid


def _generate_grid_from_pcd(pcd, directory, resolution):
    executable = os.path.join(get_package_prefix('lio_backend'), 'lib', 'lio_backend', 'pcd_to_grid')
    try:
        result = subprocess.run([executable, str(pcd), str(directory), str(resolution),
                                 '--ground-tile-size', '1.0', '--floor-tolerance', '0.10',
                                 '--obstacle-min-height', '0.30', '--obstacle-max-height', '2.0'],
                                capture_output=True, text=True, timeout=120, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f'PCD grid generation failed: {exc}') from exc
    if result.returncode != 0:
        raise RuntimeError('PCD grid generation failed: ' + result.stderr.strip())
    print('[PCD_GRID] ' + result.stdout.strip(), flush=True)


def _compose(context):
    from multi_goal_to_gp_goal.georeference import road_reference_frame
    from pathlib import Path
    from launch.substitutions import TextSubstitution
    ns=LaunchConfiguration('robot_namespace').perform(context).strip('/')
    directory=Path(LaunchConfiguration('map_directory').perform(context))
    pcd=LaunchConfiguration('map_path').perform(context).strip()
    if not pcd:
        pcd=next((str(directory/name) for name in ('optimized_map.pcd','map.pcd') if (directory/name).is_file()),'')
    if not directory.is_dir() or not pcd or not Path(pcd).is_file():
        raise RuntimeError('Continuous navigation requires a saved PCD map')
    if LaunchConfiguration('map_source').perform(context)=='grid':
        raise RuntimeError('Continuous navigation uses PCD localization; grid-only AMCL is retired')
    graph=directory/'net.yaml'
    alignment=road_reference_frame(graph.read_text(encoding='utf-8'))
    if alignment['rms']>.5 or alignment['max_error']>1.:
        raise RuntimeError('Map geographic reference residual too high; optimize GPS anchors first')
    original=LaunchConfiguration('params_file').perform(context)
    data=yaml.safe_load(Path(original).read_text(encoding='utf-8'))
    bridge=data['nav2_input_bridge']['ros__parameters']
    bridge.update(dict(zip(('reference_latitude','reference_longitude','reference_altitude'),alignment['origin'])))
    bridge['goal_output_frame']='map'
    bridge['map_from_enu']=list(map(float,alignment['map_from_enu']))
    cloud=data['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']['pointcloud']
    cloud['topic']='/'+ns+'/cloud_registered_body'
    cloud['sensor_frame']='livox_frame'
    with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',prefix='continuous_nav_',delete=False) as f:
        yaml.safe_dump(data,f,sort_keys=False)
        config=f.name
    sim=ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)
    frame=ns+'/map'
    planner_mode=LaunchConfiguration('global_planner_mode').perform(context)
    tomogram=LaunchConfiguration('tomogram_path').perform(context)
    if tomogram:
        raise RuntimeError('This unified navigation composition uses Omni A* or road topology')
    grid, temporary_grid = prepare_pcd_grid(
        pcd, directory, LaunchConfiguration('pcd_grid_resolution').perform(context),
        _generate_grid_from_pcd)
    print(f'[PCD_GRID] using {grid} temporary={temporary_grid}', flush=True)
    metadata=yaml.safe_load(grid.read_text(encoding='utf-8')) or {}
    if not metadata.get('image') or not (grid.parent/metadata['image']).is_file():
        raise RuntimeError('Invalid map.yaml image')
    planner_params=nav2._rewrite_params_with_namespace(context,TextSubstitution(text=config),LaunchConfiguration('robot_namespace'))
    def cleanup(_):
        for f in (config,planner_params):
            try: os.unlink(f)
            except FileNotFoundError: pass
        if temporary_grid: shutil.rmtree(grid.parent,ignore_errors=True)
        return []
    fuse_gps=LaunchConfiguration('nav_mode').perform(context)=='gps_navigation'
    actions=[
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('lio_backend'),'launch','backend.launch.py'])),
            launch_arguments={'robot_namespace':ns,'mode':'localization','map_path':pcd,
                              'map_frame':frame,'odom_frame':ns+'/lio_internal',
                              'imu_frame':ns+'/imu_link','use_sim_time':LaunchConfiguration('use_sim_time')}.items()),
        Node(package='robot_launch',executable='continuous_localization',name='continuous_localization',
             namespace=ns,output='screen',sigterm_timeout='15',sigkill_timeout='5',parameters=[{
                'reference_origin':list(map(float,alignment['origin'])),
                'map_from_enu':list(map(float,alignment['map_from_enu'])),
                'fuse_gps':fuse_gps,'use_sim_time':sim,
                'allow_fcu_parameter_writes':ParameterValue(LaunchConfiguration('allow_fcu_parameter_writes'),value_type=bool)}]),
        IncludeLaunchDescription(ComponentSource(nav2.generate_launch_description),
            launch_arguments={'robot_namespace':ns,'params_file':config,'use_foxglove':'false',
                'nav_cmd_vel_topic':'cmd_vel_nav_raw','odom_topic':'odom',
                'use_static_map_odom':'true','use_nav2_input_bridge':'true',
                'use_independent_localization_correction':'false',
                'input_odom_topic':'navigation/fused_odom','input_odom_fallback_topic':'',
                'publish_base_odometry':'true','use_straight_planner':'false',
                'use_sim_time':LaunchConfiguration('use_sim_time')}.items()),
        Node(package='nav2_map_server',executable='map_server',name='map_server',namespace=ns,
             parameters=[{'yaml_filename':str(grid),'frame_id':frame,'use_sim_time':sim}],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='map_lifecycle_manager',namespace=ns,
             parameters=[{'autostart':True,'node_names':['map_server'],'use_sim_time':sim}],output='screen'),
    ]
    overrides={'use_sim_time':sim}
    if planner_mode=='road':
        overrides.update({'planner_plugins':['GridBased'],'GridBased.plugin':'nav2_road_network_planner/RoadNetworkPlanner',
                          'GridBased.graph_file':str(graph.resolve())})
    actions.extend([
        Node(package='nav2_planner',executable='planner_server',name='planner_server',namespace=ns,
             parameters=[planner_params,overrides],output='screen'),
        Node(package='nav2_net_system',executable='net_navigator_node',name='net_navigator',namespace=ns,
             parameters=[{'global_frame':frame,'robot_base_frame':ns+'/base_link',
                'follow_path_action':'follow_path','compute_path_action':'compute_path_to_pose',
                'controller_id':'FollowPath','goal_checker_id':'general_goal_checker',
                'require_localization_ready':True,'localization_ready_source':'navigation','use_sim_time':sim}],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='net_lifecycle_manager',namespace=ns,
             parameters=[{'autostart':True,'node_names':['planner_server','net_navigator'],'use_sim_time':sim}],output='screen'),
        IncludeLaunchDescription(ComponentSource(pipeline.generate_launch_description),
            launch_arguments={'robot_namespace':ns,'patrol_nav2_params_yaml':config,
                'use_sim_time':LaunchConfiguration('use_sim_time'),'mqtt':LaunchConfiguration('mqtt'),
                'address':LaunchConfiguration('address'),'mqtt_username':LaunchConfiguration('mqtt_username'),
                'mqtt_passwd':LaunchConfiguration('mqtt_passwd'),
                'inspection_search_mode':LaunchConfiguration('inspection_search_mode'),
                'gps_area_enu_frame':frame}.items()),
        real_common.coordination(require_task_lease=False,require_localization_state=True,
                                 cloud_topic='cloud_registered_body'),
        real_common.twist_mux(),real_common.remote_override(),
    ])
    return actions

def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_compose)])
