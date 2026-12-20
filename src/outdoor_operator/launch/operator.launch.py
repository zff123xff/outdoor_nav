"""Independent, SSH-tunneled operator API and bounded telemetry."""
import os
import re
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def compose(context):
    ns=LaunchConfiguration('robot_namespace').perform(context).strip('/')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*',ns):
        raise ValueError('Invalid robot namespace')
    prefix='^/'+re.escape(ns)+'/'
    names=['backend_status','navigation/localization_ready','navigation/localization_status',
           'manager/status','manager/log','operator/live_cloud','operator/preview_cloud','operator/selection',
           'telemetry/map','telemetry/mapping_grid','telemetry/odom','telemetry/cmd_vel',
           'telemetry/map_pose','telemetry/map_to_odom','telemetry/local_costmap',
           'telemetry/global_costmap','telemetry/global_path','telemetry/plan',
           'telemetry/teb_global_plan','telemetry/teb_local_plan','telemetry/teb_candidate_plan',
           'telemetry/teb_local_guide','telemetry/teb_endpoint_check',
           'telemetry/teb_poses','telemetry/teb_markers']
    services=('get_status','list_maps','start_mode','stop_mode','set_initial_pose','send_goal',
              'send_gps_goal','start_area_search','cancel_task','save_map','load_editable_map',
              'save_editable_map','load_road_network','save_road_network','preview_map',
              'update_keepout_mask')
    settings={k:LaunchConfiguration(k) for k in ('workspace','map_root','params_file')}
    settings.update({k:ParameterValue(LaunchConfiguration(k),value_type=bool)
                     for k in ('allow_control','allow_motion','allow_map_write')})
    return [
        Node(package='outdoor_operator',executable='robot_manager.py',namespace=ns,
             name='robot_manager',parameters=[settings],output='screen',
             remappings=[('tf','/tf'),('tf_static','/tf_static')]),
        Node(package='outdoor_operator',executable='runtime_keepout_manager.py',namespace=ns,
             name='runtime_keepout_manager',parameters=[{
                 'workspace':LaunchConfiguration('workspace'),
                 'map_root':LaunchConfiguration('map_root'),
                 'allow_map_write':ParameterValue(LaunchConfiguration('allow_map_write'),value_type=bool),
             }],output='screen'),
        Node(package='outdoor_operator',executable='telemetry_bridge.py',namespace=ns,
             name='operator_telemetry',parameters=[{
                 'cloud_hz':ParameterValue(LaunchConfiguration('cloud_hz'),value_type=float),
                 'max_points':ParameterValue(LaunchConfiguration('max_points'),value_type=int),
                 'path_hz':ParameterValue(LaunchConfiguration('path_hz'),value_type=float),
                 'costmap_hz':ParameterValue(LaunchConfiguration('costmap_hz'),value_type=float),
                 'odom_hz':ParameterValue(LaunchConfiguration('odom_hz'),value_type=float),
             }],output='screen'),
        Node(package='foxglove_bridge',executable='foxglove_bridge',name='foxglove_bridge',
             output='screen',parameters=[{
                 'address':'127.0.0.1','port':8765,'tls':False,
                 'topic_whitelist':['^/tf$','^/tf_static$','^/rosout$']+[prefix+n+'$' for n in names],
                 'service_whitelist':[prefix+'manager/'+n+'$' for n in services],
                 'client_topic_whitelist':[prefix+'operator/pick_initialpose$',prefix+'operator/pick_goal$'],
                 'param_whitelist':['(?!)'],
                 'capabilities':['connectionGraph','services','clientPublish'],
                 'max_qos_depth':1,'send_buffer_limit':24000000,
             }])
    ]


def generate_launch_description():
    workspace=os.environ.get('OUTDOOR_NAV_ROOT',os.path.expanduser('~/ww/outdoor_nav_1111'))
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace',default_value='robot_1'),
        DeclareLaunchArgument('workspace',default_value=workspace),
        DeclareLaunchArgument('map_root',default_value='',description='Optional narrower browsing root; empty uses workspace'),
        DeclareLaunchArgument('params_file',default_value=''),
        DeclareLaunchArgument('allow_control',default_value='false'),
        DeclareLaunchArgument('allow_motion',default_value='false'),
        DeclareLaunchArgument('allow_map_write',default_value='false'),
        DeclareLaunchArgument('cloud_hz',default_value='2.0'),
        DeclareLaunchArgument('max_points',default_value='10000'),
        DeclareLaunchArgument('path_hz',default_value='5.0'),
        DeclareLaunchArgument('costmap_hz',default_value='2.0'),
        DeclareLaunchArgument('odom_hz',default_value='10.0'),
        OpaqueFunction(function=compose),
    ])
