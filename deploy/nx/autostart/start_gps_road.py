#!/usr/bin/env python3
"""Validate and exclusively own a GPS-road navigation launch; never start hardware."""
import fcntl
import math
import os
from pathlib import Path
import re
import sys
import time


WORKSPACE = Path(__file__).resolve().parents[3]
# Reuse the same allowlist/graph parser as Operator, not a new process matcher.
sys.path.insert(0, str(WORKSPACE / 'src/outdoor_operator/scripts'))
from external_navigation_cleanup import NAV_EXECUTABLES, matches


def configuration(workspace, env):
    from road_network_io import parse_net
    from multi_goal_to_gp_goal.georeference import road_reference_frame
    namespace = env.get('NAMESPACE', 'robot_1')
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', namespace):
        raise ValueError('Invalid NAMESPACE')
    configured = env.get('GPS_ROAD_MAP_DIRECTORY', '').strip()
    if not configured:
        raise ValueError('Set GPS_ROAD_MAP_DIRECTORY in gps-road.env')
    directory = (workspace / configured).resolve(strict=True)
    if not directory.is_dir():
        raise ValueError('GPS_ROAD_MAP_DIRECTORY must be a directory')
    selected = env.get('GPS_ROAD_MAP_PATH', '').strip()
    if selected:
        pcd = (directory / selected).resolve(strict=True)
    else:
        pcd = next((p.resolve() for p in (directory / 'optimized_map.pcd', directory / 'map.pcd')
                    if p.is_file()), None)
    if pcd is None or not pcd.is_file() or pcd.suffix.lower() != '.pcd' or pcd.parent != directory:
        raise ValueError('Select an existing PCD inside GPS_ROAD_MAP_DIRECTORY')
    graph_file = directory / 'net.yaml'
    if not graph_file.is_file() or graph_file.stat().st_size > 4_000_000:
        raise ValueError('GPS road navigation requires a valid net.yaml')
    raw = graph_file.read_text(encoding='utf-8')
    if not parse_net(raw).edges:
        raise ValueError('net.yaml contains no roads')
    alignment = road_reference_frame(raw)
    cloud = env.get('GPS_ROAD_USE_GPS_LIO_CLOUD', 'true').lower()
    if cloud not in ('true', 'false'):
        raise ValueError('GPS_ROAD_USE_GPS_LIO_CLOUD must be true or false')
    wait = float(env.get('GPS_ROAD_HARDWARE_WAIT_S', '30'))
    if not math.isfinite(wait) or not 0 <= wait <= 120:
        raise ValueError('GPS_ROAD_HARDWARE_WAIT_S must be between 0 and 120')
    cmd = ['ros2', 'launch', 'robot_launch', 'real.launch.py',
           'robot_namespace:=' + namespace, 'nav_mode:=gps_navigation',
           'navigation_only:=true', 'use_sim_time:=false', 'use_auto_origin:=true',
           'global_planner_mode:=road', 'map_source:=pcd',
           'map_directory:=' + str(directory), 'map_path:=' + str(pcd),
           'use_gps_lio_cloud:=' + cloud, 'mqtt:=false']
    params = env.get('GPS_ROAD_PARAMS_FILE', '').strip()
    if params:
        path = (workspace / params).resolve(strict=True)
        if not path.is_file():
            raise ValueError('GPS_ROAD_PARAMS_FILE must be a file')
        cmd.append('params_file:=' + str(path))
    return namespace, cloud == 'true', wait, cmd, alignment


def graph_status(node, namespace, use_lio_cloud):
    ns = '/' + namespace
    names = [name for name, node_ns in node.get_node_names_and_namespaces() if node_ns == ns]
    navigation = set(NAV_EXECUTABLES) | {'point_goal_executor', 'patrol_node'}
    already_running = sorted(set(names) & navigation)
    if already_running:
        raise RuntimeError('Existing navigation nodes; stop them first: ' + ', '.join(already_running))
    counts = {'go2w_driver': names.count('go2w_driver'),
              ns + '/livox/lidar': node.count_publishers(ns + '/livox/lidar'),
              ns + '/mavros/odom': node.count_publishers(ns + '/mavros/odom')}
    if use_lio_cloud:
        counts['fast_lio_gps'] = names.count('fast_lio_gps')
        topic = ns + '/gps_lio/cloud_registered_body'
        counts[topic] = node.count_publishers(topic)
    duplicate = [key for key, count in counts.items() if count > 1]
    if duplicate:
        raise RuntimeError('Duplicate hardware publishers/nodes: ' + ', '.join(duplicate))
    return [key for key, count in counts.items() if count == 0]


def wait_for_hardware(namespace, cloud, wait):
    import rclpy
    from rclpy.node import Node
    rclpy.init(args=[])
    node = Node('gps_road_start_check', namespace='/' + namespace)
    try:
        deadline = time.monotonic() + wait
        while True:
            missing = graph_status(node, namespace, cloud)
            if not missing:
                return
            if time.monotonic() >= deadline:
                raise RuntimeError('Hardware not ready: ' + ', '.join(missing))
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def acquire_ownership(workspace, namespace):
    fd = os.open(workspace / ('.operator-' + namespace + '.lock'),
                 os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise RuntimeError('Operator or GPS-road service already owns this namespace; stop it first')
    return fd


def reject_external(workspace, namespace):
    active = matches(workspace, namespace)
    if active:
        raise RuntimeError('Existing navigation processes; stop them first: ' +
                           ', '.join(f'{name}:{pid}' for pid, _, name in active))


def main():
    namespace, cloud, wait, cmd, alignment = configuration(WORKSPACE, os.environ)
    fd = acquire_ownership(WORKSPACE, namespace)
    try:
        reject_external(WORKSPACE, namespace)
        wait_for_hardware(namespace, cloud, wait)
        reject_external(WORKSPACE, namespace)
        print(f"[gps road] namespace={namespace} GPS anchor={alignment['origin']} "
              f"yaw={alignment['yaw_deg']:.6f} deg RMS={alignment['rms']:.3f} m", flush=True)
        print('[gps road] starting navigation only: ' + ' '.join(cmd), flush=True)
        # Preserve ownership across exec; release only when the launch exits.
        os.set_inheritable(fd, True)
        os.execvp(cmd[0], cmd)
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, ImportError) as exc:
        print(f'[gps road] startup refused: {exc}', file=sys.stderr)
        sys.exit(1)
