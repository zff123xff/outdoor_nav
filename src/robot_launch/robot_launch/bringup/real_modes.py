"""ROS-independent mode contracts shared by the shell and real launch router.

An integration blocker is deliberately not a package-existence check: finding
an upstream package does not establish its TF, task or velocity contract.
"""
from dataclasses import dataclass
import argparse
import re


@dataclass(frozen=True)
class Component:
    name: str
    role: str
    state: str = 'existing'
    switch: str = ''


@dataclass(frozen=True)
class Mode:
    name: str
    factory_module: str
    localization: str
    components: tuple
    lifecycle_nodes: tuple
    actions: tuple
    blockers: tuple = ()


COMMON = (
    Component('go2w_driver', 'cmd_vel -> /api/sport/request', switch='use_go2w_driver'),
    Component('mid360_driver', 'single physical lidar driver', switch='use_mid360'),
    Component('base_link_to_lidar_tf', 'unique lidar mount TF'),
    Component('base_link_to_camera_tf', 'optional camera mount from navigation YAML'),
    Component('controller_server + local_costmap', 'single FollowPath server and obstacle map'),
    Component('lifecycle_manager_navigation', 'activate only this mode lifecycle nodes'),
    Component('twist_mux', 'cmd_vel_nav / cmd_vel_remote -> cmd_vel'),
    Component('remote_override', 'control/body_cmd -> cmd_vel_remote'),
    Component('foxglove_bridge', 'read-only visualization', switch='use_foxglove'),
)
NEW_COORDINATION = (
    Component('localization_readiness', 'odom / TF / cloud freshness', 'implemented'),
    Component('navigation_velocity_gate', 'cmd_vel_nav_raw -> cmd_vel_nav', 'implemented'),
    Component('task_coordinator_v2', 'mode admission and exclusive task ownership', 'implemented'),
)

MODES = {
    'gps_navigation': Mode(
        'gps_navigation', 'robot_launch.bringup.point_goal', 'mavros',
        COMMON + NEW_COORDINATION[:2] + (
            Component('map_to_odom_tf', 'GPS navigation frame alignment from existing bridge'),
            Component('mavros + mavros_global_rate', 'FCU transport and GPS stream request', switch='use_mavros'),
            Component('nav2_input_bridge', 'sole reliable odom and odom -> base_link TF; GPS goal conversion'),
            Component('GPS auxiliary cloud (fast_lio_gps)', 'consume the hardware-owned cloud; does not control the auxiliary process', switch='use_gps_lio_cloud'),
            Component('lidar_deskew', 'FCU odometry motion compensation when hardware LIO cloud is not selected; real mode only, configurable in YAML', switch='!use_gps_lio_cloud'),
            Component('gps_origin_alignment', 'read FCU EKF origin; align to navigation reference without FCU writes', switch='use_auto_origin'),
            Component('straight_planner', 'NavigateToPose -> FollowPath'),
            Component('pipeline_dispatcher', 'legacy task admission and dispatch'),
            Component('point_goal_executor + patrol_node + multi_point_executor', 'legacy 140/141/145 primitives'),
            Component('area_search_co_search', 'legacy bounded area search 142'),
            Component('target_inspection_executor', 'legacy target inspection 143'),
            Component('search_target_visitor + search_inspection_executor', 'optional 143 search observation', switch='inspection_search_mode'),
            Component('mqtt_task_gateway', 'legacy MQTT task input', switch='mqtt'),
        ),
        ('controller_server', 'straight_planner'),
        ('navigate_to_pose: straight_planner', 'follow_path: controller_server',
         'point_goal / patrol / multi_point / area_search / target_inspection: legacy executors'),
    ),
    'lidar_mapping': Mode(
        'lidar_mapping', 'robot_launch.bringup.lidar_mapping', 'lio_mapping',
        COMMON + NEW_COORDINATION + (
            Component('fast_lio', 'continuous LiDAR-IMU odom in indoor or outdoor scenes; TF disabled', 'adaptation'),
            Component('lio_backend', 'mapping mode: new map or old-map localization plus incremental keyframes; optimized map versions', 'implemented'),
            Component('nav2_input_bridge + map_to_odom_tf_adapter', 'input bridge publishes odom -> base_link; adapter publishes backend map -> odom correction', 'implemented'),
            Component('mid360_pointcloud', 'existing driver PointCloud2, FAST-LIO MID360 handler', 'adaptation'),
            Component('search_region', 'select bounded task region independently of co-search', 'implemented'),
            Component('co_search', 'consume SearchRegion and live point clouds to generate frontier paths', 'implemented'),
            Component('mapping_motion', 'AreaSearch ENU rectangle -> SearchRegion -> co-search FollowPath', 'implemented'),
            Component('map_session_writer', 'save a new PCD and poses without overwriting the old map', 'implemented'),
            Component('mqtt_task_gateway_v2', 'mapping/search task input', 'pending', 'mqtt'),
        ),
        ('controller_server',),
        ('map checkpoint: /<ns>/optimize_and_save_map service',
         'AreaSearch ENU -> SearchRegion -> co-search -> FollowPath: controller_server'),
        (),
    ),
    'network_nav': Mode(
        'network_nav', 'robot_launch.bringup.network_nav', 'map_bundle',
        COMMON + NEW_COORDINATION + (
            Component('fast_lio + lio_backend', 'PCD localization or FAST-LIO odom plus AMCL on 2D map', 'implemented'),
            Component('map_to_odom_tf_adapter', 'PCD correction; AMCL owns map TF in 2D mode', 'implemented'),
            Component('mid360_pointcloud', 'existing driver PointCloud2, FAST-LIO MID360 handler', 'adaptation'),
            Component('map_bundle_loader', 'generate a 2D planning grid from PCD or load map.yaml for AMCL', 'implemented'),
            Component('planner_server', 'ComputePathToPose over the saved map occupancy grid', 'implemented'),
            Component('net_navigator', 'NavigateToPose -> rolling FollowPath slices', 'implemented'),
        ),
        ('controller_server', 'planner_server', 'net_navigator', 'map_server', 'amcl (grid only)'),
        ('navigate_to_pose: net_navigator',
         'compute_path_to_pose: planner_server', 'follow_path: controller_server'),
        (),
    ),
}

# GPS mode uses the gate with legacy task admission; new modes also require
# an exclusive coordinator lease once their primitive executors are integrated.
SWITCH_DEFAULTS = {
    'use_go2w_driver': True, 'use_mid360': True, 'use_foxglove': True,
    'mqtt': False, 'inspection_search_mode': False, 'use_sim_time': False,
}


def get_mode(name):
    try:
        return MODES[name]
    except KeyError:
        raise ValueError('nav_mode must be one of: ' + ', '.join(MODES)) from None


def resolve_options(name, options):
    """Resolve mode-dependent auto defaults without ROS or hardware access."""
    mode = get_mode(name)
    if 'enable_lio_velocity_aiding' in options:
        raise ValueError('enable_lio_velocity_aiding belongs to hardware.launch.py; '
                         'use use_gps_lio_cloud for GPS navigation')
    resolved = dict(options)
    ns = str(options.get('robot_namespace', 'robot_1')).strip('/')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', ns):
        raise ValueError('robot_namespace must be a nonempty valid ROS namespace')
    resolved['robot_namespace'] = ns
    for key, default in {**SWITCH_DEFAULTS, 'use_mavros': False,
                         'use_auto_origin': name == 'gps_navigation'}.items():
        value = str(options.get(key, 'auto')).lower()
        if value == 'auto':
            value = str(default).lower()
        if value not in ('true', 'false'):
            raise ValueError(f'{key} must be true or false (or auto for mode defaults)')
        resolved[key] = value
    # Operator owns navigation only, so its MID360 is external. Legacy
    # full-stack (embedded MID360) and simulated runs have no hardware LIO
    # to consume by default. Never select it for mapping/network modes.
    cloud = str(options.get('use_gps_lio_cloud', 'auto')).lower()
    if cloud == 'auto':
        cloud = str(name == 'gps_navigation'
                    and resolved['use_mid360'] == 'false'
                    and resolved['use_sim_time'] == 'false').lower()
    if cloud not in ('true', 'false'):
        raise ValueError('use_gps_lio_cloud must be true, false or auto')
    if cloud == 'true' and resolved['use_sim_time'] == 'true':
        raise ValueError('use_gps_lio_cloud=true requires real sensor time')
    resolved['use_gps_lio_cloud'] = cloud
    source = options.get('localization_source', 'auto')
    if source not in ('auto', mode.localization):
        raise ValueError(f'{name} requires localization_source={mode.localization}')
    resolved['localization_source'] = mode.localization
    if name != 'gps_navigation':
        for key in ('use_mavros', 'use_auto_origin', 'inspection_search_mode', 'use_gps_lio_cloud'):
            if resolved[key] == 'true':
                raise ValueError(f'{key}=true is not supported in {name}; localization/legacy tasks must not overlap')
    return resolved


def require_ready(name):
    mode = get_mode(name)
    if mode.blockers:
        raise RuntimeError(
            f'{name}: launch framework only; no nodes started. Integration required: '
            + '; '.join(mode.blockers)
            + '. Use --describe-mode to inspect the component contract.')


def describe(name, options):
    mode = get_mode(name)
    resolved = resolve_options(name, options)
    lines = [f'nav_mode={name} namespace={resolved["robot_namespace"]}',
             f'localization={mode.localization}',
             'status=' + ('framework_only (NO NODES STARTED)' if mode.blockers else 'wired (hardware readiness not verified)'),
             'Components (existing=reused implementation; pending/adaptation=not integrated):']
    for component in mode.components:
        if component.switch.startswith('!'):
            selected = resolved[component.switch[1:]] == 'false'
        else:
            selected = not component.switch or resolved[component.switch] == 'true'
        lines.append(f'  [{"selected" if selected else "disabled"}] [{component.state}] '
                     f'{component.name}: {component.role}')
    lines += ['Lifecycle: ' + ', '.join(mode.lifecycle_nodes), 'Actions:']
    lines.extend('  ' + action for action in mode.actions)
    if mode.blockers:
        lines.append('Blocking integrations: ' + '; '.join(mode.blockers))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='reject unavailable runtime modes')
    parser.add_argument('arguments', nargs='*', help='ROS-style name:=value overrides')
    args = parser.parse_args(argv)
    values = {}
    for argument in args.arguments:
        if ':=' not in argument:
            parser.error('expected name:=value, got ' + argument)
        key, value = argument.split(':=', 1)
        values[key] = value
    mode = values.get('nav_mode', 'gps_navigation')
    try:
        if args.check:
            resolve_options(mode, values)
            require_ready(mode)
        else:
            print(describe(mode, values))
    except (ValueError, RuntimeError) as exc:
        parser.exit(2, str(exc) + '\n')


if __name__ == '__main__':
    main()
