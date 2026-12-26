#!/usr/bin/env python3
"""Stop explicitly identified local navigation processes, never hardware."""
import argparse
import fcntl
import os
from pathlib import Path
import re
import signal
import time

# Exact ROS node name -> package/executable pairs. A name alone is not proof.
NAV_EXECUTABLES = {
    'continuous_localization': ('robot_launch', 'continuous_localization'),
    'controller_server': ('nav2_controller', 'controller_server'),
    'planner_server': ('nav2_planner', 'planner_server'),
    'straight_planner': ('nav2_straight_planner', 'straight_planner_node'),
    'net_navigator': ('nav2_net_system', 'net_navigator_node'),
    'fast_lio_mapping': ('fast_lio', 'fastlio_mapping'),
    'lio_backend_mapping': ('lio_backend', 'lio_backend_node'),
    'lio_backend': ('lio_backend', 'lio_backend_node'),
    'slam_occupancy_grid': ('lio_backend', 'slam_occupancy_grid_node'),
    'nav2_input_bridge': ('nav2_input_bridge', 'input_bridge_node'),
    'area_search_co_search': ('co_search_nav', 'co_search_executor'),
    'localization_readiness': ('nav_coordination', 'localization_readiness'),
    'navigation_velocity_gate': ('nav_coordination', 'navigation_velocity_gate'),
    'task_coordinator_v2': ('nav_coordination', 'task_coordinator_v2'),
    'twist_mux': ('twist_mux', 'twist_mux'),
    'lidar_deskew': ('robot_launch', 'lidar_deskew'),
    'mavros_odom_relay': ('mavros_odom_relay', 'mavros_odom_relay'),
    'lifecycle_manager_navigation': ('nav2_lifecycle_manager', 'lifecycle_manager'),
    'map_lifecycle_manager': ('nav2_lifecycle_manager', 'lifecycle_manager'),
    'localization_lifecycle_manager': ('nav2_lifecycle_manager', 'lifecycle_manager'),
    'net_lifecycle_manager': ('nav2_lifecycle_manager', 'lifecycle_manager'),
    'map_server': ('nav2_map_server', 'map_server'),
    'amcl': ('nav2_amcl', 'amcl'),
    'cloud_to_scan': ('robot_launch', 'cloud_to_scan'),
    'map_to_odom_tf_adapter': ('robot_launch', 'map_to_odom_tf_adapter'),
    'tomogram_planner': ('robot_launch', 'tomogram_planner'),
    'pipeline_dispatcher': ('task_pipeline', 'pipeline_dispatcher'),
    'multi_point_executor': ('task_pipeline', 'multi_point_executor'),
    'mqtt_task_gateway': ('task_pipeline', 'mqtt_task_gateway'),
    'target_inspection_executor': ('task_pipeline', 'target_inspection_executor'),
    'search_target_visitor': ('task_pipeline', 'target_inspection_executor'),
    'search_inspection_executor': ('task_pipeline', 'search_inspection_executor'),
    'base_to_odom_tf': ('tf2_ros', 'static_transform_publisher'),
}


def executable_args(argv):
    """Actual executable argv, allowing one Python shebang interpreter."""
    if argv and re.fullmatch(r'python(?:[0-9]+(?:\.[0-9]+)?)?', Path(argv[0]).name):
        return argv[1:]
    return argv


def identify(argv, workspace, namespace, cwd):
    args = executable_args(argv)
    if not args:
        return None
    exe = Path(args[0])
    # A standalone navigation-only launch can be stopped before its children.
    # Never kill a full-stack launch which could own hardware.
    if (exe.name == 'ros2' and args[1:4] == ['launch', 'robot_launch', 'real.launch.py']
            and exe.is_absolute() and len(exe.parts) == 6 and exe.parts[1:3] == ('opt', 'ros')
            and exe.parts[-2] == 'bin' and cwd == workspace):
        values = [a for a in args[4:] if ':=' in a]
        opts = dict(a.split(':=', 1) for a in values)
        flags = ('use_go2w_driver', 'use_mid360', 'use_mavros', 'use_foxglove')
        legacy_navigation_only = all(opts.get(k) == 'false' for k in flags)
        current_navigation_only = (opts.get('navigation_only') == 'true'
                                   and all(opts.get(k, 'false') == 'false' for k in flags))
        if (len(opts) == len(values) and opts.get('robot_namespace') == namespace
                and (legacy_navigation_only or current_navigation_only)):
            return 'navigation-only launch'
        return None
    if not exe.is_absolute() or '..' in exe.parts or len(exe.parts) < 4 or exe.parts[-3] != 'lib':
        return None
    # The launcher can use an installed (including symlink-install) package
    # or a distro-provided executable, e.g. twist_mux. Do not resolve symlinks:
    # their absolute launch argv encodes the package identity.
    under_workspace = exe.is_relative_to(workspace / 'install')
    distro = len(exe.parts) == 7 and exe.parts[1:3] == ('opt', 'ros')
    if not (under_workspace or distro):
        return None
    if '--ros-args' not in args:
        return None
    ros = args[args.index('--ros-args') + 1:]
    # Only exact __ns / __node remaps; conflicting remaps are ambiguous.
    nss = [a.split(':=', 1)[1] for a in ros if a.startswith('__ns:=')]
    names = [a.split(':=', 1)[1] for a in ros if a.startswith('__node:=')]
    if nss != ['/' + namespace] or len(names) > 1:
        return None
    key = names[0] if names else exe.name
    if NAV_EXECUTABLES.get(key) != (exe.parts[-2], exe.name):
        return None
    return key


def matches(workspace, namespace):
    domain = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
    result = []
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal() or int(path.name) == os.getpid():
            continue
        try:
            if path.stat().st_uid != os.geteuid():
                continue
            stat = (path / 'stat').read_text()
            fields = stat[stat.rfind(')')+2:].split()
            if fields[0] in ('Z','X','x'):
                continue
            argv = [x.decode(errors='surrogateescape') for x in
                    (path/'cmdline').read_bytes().split(b'\0') if x]
            env = dict(x.split(b'=', 1) for x in (path/'environ').read_bytes().split(b'\0') if b'=' in x)
            if (env.get(b'ROS_DOMAIN_ID', b'0') or b'0').decode() != domain:
                continue
            name = identify(argv, workspace, namespace, (path/'cwd').resolve(strict=True))
            if name:
                result.append((int(path.name), fields[19], name))
        except (OSError, IndexError, ValueError, UnicodeError):
            continue
    return sorted(result)


def stop_candidates(workspace, namespace, candidates, log):
    # pidfd pins process identity even if PID is recycled during escalation.
    opened = {}
    try:
        for pid, start, name in candidates:
            try:
                fd = os.pidfd_open(pid)
            except ProcessLookupError:
                continue
            if (pid, start, name) not in matches(workspace, namespace):
                os.close(fd)
                continue
            opened[(pid, start, name)] = fd
            log(f'External navigation cleanup: {name} pid={pid}')
        for sig, duration in ((signal.SIGINT, 4.), (signal.SIGTERM, 2.), (signal.SIGKILL, 1.)):
            live = set(matches(workspace, namespace)) & opened.keys()
            if not live:
                break
            for key in sorted(live, key=lambda k: (k[2] != 'navigation_velocity_gate', k[0])):
                try:
                    signal.pidfd_send_signal(opened[key], sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                if not set(matches(workspace, namespace)) & opened.keys():
                    break
                time.sleep(.1)
    finally:
        for fd in opened.values():
            os.close(fd)


def cleanup(workspace, namespace, log=print, apply=True):
    workspace = Path(workspace).resolve(strict=True)
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', namespace):
        raise ValueError('invalid robot namespace')
    candidates = matches(workspace, namespace)
    if not apply:
        for pid, _, name in candidates:
            log(f'{name} pid={pid}')
        return candidates
    # Stop only identified navigation launchers first, allowing normal ROS shutdown.
    stop_candidates(workspace, namespace,
                    [p for p in candidates if p[2] == 'navigation-only launch'], log)
    # Detached node processes may remain, including ones with no launch parent.
    stop_candidates(workspace, namespace, matches(workspace, namespace), log)
    remaining = matches(workspace, namespace)
    if remaining:
        log('External navigation still running: ' + ', '.join(f'{x[2]}:{x[0]}' for x in remaining))
    return remaining


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', default=str(Path.home()/'ww/outdoor_nav_1111'))
    parser.add_argument('--namespace', default='robot_1')
    parser.add_argument('--apply', action='store_true', help='Signal matched processes (default: preview only)')
    args = parser.parse_args()
    workspace = Path(args.workspace).resolve(strict=True)
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', args.namespace):
        parser.error('invalid robot namespace')
    if not args.apply:
        cleanup(workspace, args.namespace, apply=False)
        return
    fd = os.open(workspace / ('.operator-' + args.namespace + '.lock'),
                 os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('stop the existing operator before manual cleanup')
        if cleanup(workspace, args.namespace):
            raise SystemExit(1)
    finally:
        os.close(fd)


if __name__ == '__main__':
    main()
