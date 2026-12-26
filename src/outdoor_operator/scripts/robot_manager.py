#!/usr/bin/env python3
"""Operator RPC server. Own only its child launch group; never accept arbitrary shell."""
import ast
import fcntl
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, FollowPath, ComputePathToPose
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from task_interfaces.action import AreaSearch
from task_interfaces.msg import Task, TaskStatus
from tf2_ros import Buffer, TransformListener
from multi_goal_to_gp_goal.coordinates import lla_to_enu
from typed_api import TypedAPI
from map_preview import MapPreview
from road_network_viz import RoadNetwork
from gps_points_viz import GpsPoints
from gps_points_store import origin_from_parameters, REFERENCE_NAMES, coordinates
from owned_launch import OwnedLaunch
from external_navigation_cleanup import cleanup, matches, NAV_EXECUTABLES
from map_store import within, read_grid, map_pcd, _regular, MAX_PCD_BYTES, MAX_STREAM_PCD_BYTES, resolve_map_root

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
MODES = ('gps_navigation', 'lidar_mapping', 'network_nav')
NAV_NODES = {'controller_server', 'planner_server', 'net_navigator',
             'straight_planner', 'lio_backend', 'fast_lio', 'nav2_input_bridge',
             'navigation_velocity_gate', 'twist_mux', 'area_search_co_search',
             'auto_set_gp_origin', 'mavros_odom_relay', 'localization_readiness'} | set(NAV_EXECUTABLES)
BUSY = {'checking', 'sending', 'active', 'canceling'}


def require_navigation_only_entry():
    # Avoid a mixed-install startup: an older real.launch.py defaults to
    # spawning hardware if the new Manager omits the four legacy flags.
    entry = Path(get_package_share_directory('robot_launch')) / 'launch' / 'real.launch.py'
    tree = ast.parse(entry.read_text(encoding='utf-8'), filename=str(entry))
    if not any(isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
               and node.func.id == 'DeclareLaunchArgument' and node.args
               and isinstance(node.args[0], ast.Constant)
               and node.args[0].value == 'navigation_only' for node in ast.walk(tree)):
        raise ValueError('Installed robot_launch is not navigation-only; rebuild robot_launch and outdoor_operator together')


def number(args, key, default=None):
    value = args.get(key, default)
    if isinstance(value, bool) or value is None:
        raise ValueError('Missing or invalid number: ' + key)
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('Nonfinite number: ' + key)
    return value


def directory_at(root, name):
    if not isinstance(name, str) or not name or any(p.startswith('.') for p in Path(name).parts):
        raise ValueError('Select a visible map directory')
    path = within(root, name)
    if not path.is_dir():
        raise ValueError('Invalid map directory')
    return path


def wired_environment():
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        raise ValueError('Explicit rmw_cyclonedds_cpp environment required')
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if uri.startswith('file://'):
        xml = ET.parse(uri[7:])
    elif uri.lstrip().startswith('<'):
        xml = ET.fromstring(uri)
    else:
        raise ValueError('Use explicit single-interface CycloneDDS XML')
    interfaces = [e for e in xml.iter() if e.tag.split('}')[-1] == 'NetworkInterface']
    if (len(interfaces) != 1 or not interfaces[0].get('name')
            or interfaces[0].get('name') != os.environ.get('GO2W_NET_IFACE', interfaces[0].get('name'))):
        raise ValueError('Operator launch requires one explicitly named DDS interface')


class Manager(Node):
    def __init__(self):
        super().__init__('robot_manager')
        for key, value in (('workspace', str(Path.home() / 'ww/outdoor_nav_1111')),
                           ('map_root', ''),
                           ('params_file', ''), ('allow_control', False),
                           ('allow_motion', False), ('allow_map_write', False),
                           ('cleanup_external_navigation', True), ('use_gps_lio_cloud', True)):
            self.declare_parameter(key, value)
        self.workspace = Path(self.get_parameter('workspace').value).resolve(strict=True)
        self.root = resolve_map_root(self.workspace, self.get_parameter('map_root').value)
        self.ns = self.get_namespace().strip('/')
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', self.ns):
            raise ValueError('Nonempty single robot namespace required')
        self.frame = self.ns + '/map'
        self.control = self.get_parameter('allow_control').value
        self.motion = self.control and self.get_parameter('allow_motion').value
        self.edit = self.get_parameter('allow_map_write').value
        if self.control:
            wired_environment()
        self.lock_fd = os.open(self.workspace / ('.operator-' + self.ns + '.lock'),
                               os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        # Only a control-enabled manager holding the namespace ownership lock
        # may stop local external navigation. Read-only operator is passive.
        if self.control and self.get_parameter('cleanup_external_navigation').value:
            try:
                cleanup(self.workspace, self.ns, self.get_logger().info)
            except (OSError, RuntimeError) as exc:
                self.get_logger().error('External navigation cleanup failed: ' + str(exc))
        self.proc = None
        self.mode = ''
        self.active_map = ''
        self.source = ''
        self.expected_map = None
        self.gps_road_alignment = None
        self.started_ns = 0
        self.ready = False
        self.ready_at = 0.
        self.initial_pending = False
        self.initial_seen = False
        self.initial_stamp = 0
        self.backend_state = ""
        self.incremental_status = {}
        self.incremental_status_at = 0.
        self.costmap = None
        self.costmap_at = 0.
        self.task_state = 'idle'
        self.task_id = ''
        self.task_message = ''
        self.progress = {}
        self._goal_handle = None
        self.cancel_requested = False
        self.stop_requested = False
        self.saving = False
        self.save_state = 'idle'
        self.stopping_at = None
        self.param_future = None
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.gps_task_pub = self.create_publisher(Task, 'task', 10)
        self.gps_task_key = None
        self.gps_task_deadline = None
        self.gps_task_status = None
        self.gps_task_status_at = 0.
        self.gps_task_seq = uuid.uuid4().int % 255
        self.create_subscription(TaskStatus, 'robot_task_status', self.on_gps_task_status, 10)
        self.create_subscription(String, 'task_feedback', self.on_gps_task_event, 10)
        self.area = ActionClient(self, AreaSearch, 'area_search')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.save_client = self.create_client(Trigger, 'optimize_and_save_map')
        self.clear_localization_client = self.create_client(Trigger, 'clear_localization')
        self.localization_clear_future = None
        self.localization_clear_deadline = None
        self.map_param = self.create_client(GetParameters, 'lio_backend/get_parameters')
        self.grid_param = self.create_client(GetParameters, 'map_server/get_parameters')
        self.gps_param = self.create_client(GetParameters, 'nav2_input_bridge/get_parameters')
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.preview_pub = self.create_publisher(PointCloud2, 'operator/preview_cloud', LATCHED)
        self.status_pub = self.create_publisher(String, 'manager/status', LATCHED)
        self.log_pub = self.create_publisher(String, 'manager/log', 10)
        self.last_log = ''
        self.create_subscription(Bool, 'navigation/localization_ready', self.on_ready, LATCHED)
        self.create_subscription(String, 'backend_status', self.on_backend,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, 'slam/incremental_mapping_status',
                                 self.on_incremental_status, LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, LATCHED)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 self.on_costmap, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.map_preview = MapPreview(self)
        self.road_network = RoadNetwork(self)
        self.gps_points = GpsPoints(self)
        self.api = TypedAPI(self)
        self.create_timer(.2, self.tick)

    def on_ready(self, msg):
        self.ready, self.ready_at = bool(msg.data), time.monotonic()

    def on_backend(self, msg):
        if self.proc is None or self.stopping_at is not None:
            return
        self.backend_state = msg.data
        if self.source == 'pcd' and self.initial_pending:
            if msg.data == 'relocalization_in_progress':
                self.initial_seen = True
            elif msg.data == 'localization_committed' and self.initial_seen:
                self.initial_pending = False
                self.ready = False

    def on_incremental_status(self, msg):
        if (self.proc is None or self.stopping_at is not None or
                self.mode != 'lidar_mapping' or self.expected_map is None):
            return
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            self.incremental_status = data
            self.incremental_status_at = time.monotonic()
        except (TypeError, ValueError):
            pass

    def on_amcl(self, msg):
        if (self.source == 'grid' and self.initial_pending and msg.header.frame_id == self.frame
                and Time.from_msg(msg.header.stamp).nanoseconds > self.initial_stamp):
            self.initial_pending = False
            self.ready = False

    def on_costmap(self, msg):
        self.costmap, self.costmap_at = msg, time.monotonic()

    @property
    def gps_goal_frame(self):
        return self.ns + "/odom" if self.mode == "gps_navigation" and self.source == "gps_road" else self.frame

    def running(self):
        return self.proc is not None and not self.proc.leader_exited()

    def fresh_pose(self):
        if (not self.running() or self.stopping_at is not None or self.stop_requested or not self.ready or self.initial_pending
                or time.monotonic() - self.ready_at > .5):
            return None
        try:
            transform = self.tf.lookup_transform(self.frame, self.ns + '/base_link', Time())
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp >= max(self.started_ns, self.initial_stamp) and -.2 <= age <= 1.0:
                return transform
        except Exception:
            pass
        return None

    def status(self):
        return dict(active_mode=self.mode, mode_running=self.running(),
                    launch_pid=self.proc.pid if self.running() else 0,
                    localization_status=self.backend_state, initial_pose_ready=self.initial_pose_ready(),
                    control_enabled=self.control, motion_enabled=self.motion,
                    map_write_enabled=self.edit, mode=self.mode, running=self.running(),
                    map_directory=self.active_map, map_source=self.source,
                    browse_root=self.root.relative_to(self.workspace).as_posix(),
                    localization_ready=self.fresh_pose() is not None,
                    initial_pose_pending=self.initial_pending, backend_state=self.backend_state,
                    task_id=self.task_id, task_state=self.task_state, message=self.task_message,
                    progress=self.progress, save_state=self.save_state,
                    mapping_strategy=('incremental' if self.expected_map is not None else 'new')
                        if self.mode == 'lidar_mapping' else '',
                    incremental_mapping=self.incremental_status if
                        self.mode == 'lidar_mapping' and time.monotonic()-self.incremental_status_at < 5. else {},
                    save_service_ready=self.save_client.service_is_ready(),
                    stopping=self.stopping_at is not None or self.stop_requested,
                    external_nodes=self.external_navigation(),
                    preview_directory=self.map_preview.directory,
                    preview_pcd=self.map_preview.file,
                    active_pcd=(self.expected_map.relative_to(self.workspace).as_posix()
                                if self.source in ('pcd', 'gps_road') and self.expected_map is not None else ''))

    def initial_pose_ready_for_publish(self):
        endpoints = self.get_subscriptions_info_by_topic('/' + self.ns + '/initialpose')
        if self.source == 'pcd':
            return any(e.node_name == 'lio_backend' for e in endpoints) and self.backend_state in (
                'waiting_initialpose', 'localization_committed', 'localization_failed',
                'localization_rejected', 'localization_rejected_initialpose_range',
                'localization_cleared')
        return any(e.node_name == 'amcl' for e in endpoints)

    def initial_pose_ready(self):
        return (self.mode != 'gps_navigation' and self.running() and self.stopping_at is None and not self.stop_requested and self.expected_map is not None and self.task_state not in BUSY
                and self.initial_pose_ready_for_publish())

    def external_navigation(self):
        if self.running():
            return []
        return sorted({name for name, ns in self.get_node_names_and_namespaces()
                       if ns == '/' + self.ns and name in NAV_NODES})

    def require_control(self, movement=False):
        if not self.control or (movement and not self.motion):
            raise ValueError('Operator control/motion is disabled by robot-side launch policy')

    def require_idle(self):
        if (self.task_state in BUSY or self._goal_handle is not None or self.param_future is not None
                or self.saving or self.stopping_at is not None or self.stop_requested):
            raise ValueError('A task, save or stop operation is still pending')

    def require_running(self):
        if not self.running() or self.stopping_at is not None:
            raise ValueError('No manager-owned navigation stack is running')

    def start(self, args):
        self.require_control()
        self.require_idle()
        if self.proc is not None or self.external_navigation() or matches(self.workspace, self.ns):
            raise ValueError('Stop the existing navigation stack before launching another')
        if self.count_publishers('/' + self.ns + '/livox/lidar') != 1:
            raise ValueError('Expected exactly one live MID360 publisher; start hardware separately')
        nodes = self.get_node_names_and_namespaces()
        if sum(name == 'go2w_driver' and ns == '/' + self.ns for name, ns in nodes) != 1:
            raise ValueError('Expected exactly one Go2-W driver in robot namespace')
        mode = args.get('mode')
        if mode not in MODES:
            raise ValueError('Unsupported navigation mode')
        require_navigation_only_entry()
        cmd = ['ros2', 'launch', 'robot_launch', 'real.launch.py',
               'nav_mode:=' + mode, 'robot_namespace:=' + self.ns,
               'navigation_only:=true', 'use_sim_time:=false', 'mqtt:=false']
        if mode == 'gps_navigation':
            if self.count_publishers('/' + self.ns + '/mavros/odom') != 1:
                raise ValueError('GPS mode requires exactly one external MAVROS odometry publisher')
            cmd.append('use_auto_origin:=true')
            use_gps_lio_cloud = self.get_parameter('use_gps_lio_cloud').value
            if use_gps_lio_cloud:
                if (sum(name == 'fast_lio_gps' and ns == '/' + self.ns for name, ns in nodes) != 1
                        or self.count_publishers('/' + self.ns + '/gps_lio/cloud_registered_body') != 1):
                    raise ValueError('GPS mode requires one hardware auxiliary FAST-LIO cloud publisher; restart hardware')
            cmd.append('use_gps_lio_cloud:=' + str(use_gps_lio_cloud).lower())
        configured = self.get_parameter('params_file').value
        if configured:
            config = Path(configured).resolve(strict=True)
            if not config.is_file():
                raise ValueError('Invalid robot-side params_file')
            cmd.append('params_file:=' + str(config))
        active_map, source, expected_map = '', '', None
        gps_road_alignment = None
        if mode == 'network_nav':
            directory = directory_at(self.root, args.get('directory'))
            source = args.get('source', 'auto')
            if source not in ('auto', 'pcd', 'grid'):
                raise ValueError('Invalid map source')
            selected = args.get('pcd', '')
            pcd = (_regular(directory, within(directory, selected), MAX_PCD_BYTES)
                   if selected else map_pcd(directory))
            if pcd and pcd.suffix.lower() != '.pcd':
                raise ValueError('Invalid PCD selection')
            source = ('pcd' if pcd else 'grid') if source == 'auto' else source
            planner_mode = args.get('global_planner_mode', 'omni')
            if planner_mode not in ('omni', 'road'):
                raise ValueError('Invalid global planner mode')
            if planner_mode == 'road':
                if args.get('tomogram'):
                    raise ValueError('Road planning is not compatible with Tomogram')
                from road_network_io import parse_net
                graph = parse_net(_regular(directory, directory / 'net.yaml', 4_000_000).read_text())
                if not graph.edges:
                    raise ValueError('net.yaml contains no roads')
            cmd += ['map_directory:=' + str(directory), 'map_source:=' + source,
                    'global_planner_mode:=' + planner_mode]
            if source == 'pcd':
                if not pcd:
                    raise ValueError('PCD not found')
                expected_map = pcd.resolve()
                cmd.append('map_path:=' + str(expected_map))
                if args.get('tomogram'):
                    tomogram = _regular(directory, within(directory, args['tomogram']), MAX_PCD_BYTES)
                    if tomogram.suffix != '.pickle':
                        raise ValueError('Invalid tomogram selection')
                    cmd.append('tomogram_path:=' + str(tomogram))
            else:
                expected_map = _regular(directory, directory / 'map.yaml', 65536)
                read_grid(self.root, directory.relative_to(self.root).as_posix())
            active_map = directory.relative_to(self.root).as_posix()
        elif mode == 'gps_navigation' and args.get('global_planner_mode') == 'road':
            from road_network_io import parse_net
            from multi_goal_to_gp_goal.georeference import road_reference_frame
            directory = directory_at(self.root, args.get('directory'))
            selected = args.get('pcd', '')
            pcd = (_regular(directory, within(directory, selected), MAX_PCD_BYTES)
                   if selected else map_pcd(directory))
            if not pcd or pcd.suffix.lower() != '.pcd':
                raise ValueError('GPS road navigation requires a PCD')
            raw = _regular(directory, directory / 'net.yaml', 4_000_000).read_text()
            if not parse_net(raw).edges:
                raise ValueError('net.yaml contains no roads')
            editor = self.road_network.editor
            if editor.directory == directory and editor.dirty:
                raise ValueError('Save or discard the GPS road draft before starting navigation')
            gps_road_alignment = road_reference_frame(raw)
            active_map, source, expected_map = directory.relative_to(self.root).as_posix(), 'gps_road', pcd.resolve()
            cmd += ['map_directory:=' + str(directory), 'map_source:=pcd',
                    'map_path:=' + str(expected_map), 'global_planner_mode:=road']
        elif mode == 'lidar_mapping':
            name = args.get('output', '')
            if (not isinstance(name, str) or not name or any(not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', p) for p in Path(name).parts)):
                raise ValueError('Specify a new mapping output directory name')
            output = within(self.root, name)
            if output.exists() or not output.parent.is_dir():
                raise ValueError('Mapping output already exists')
            cmd += ['map_output_dir:=' + str(output), 'pcd_only:=' + str(bool(args.get('pcd_only', True))).lower(),
                    'enable_area_search:=' + str(bool(args.get('area_search', True))).lower()]
            if args.get('directory'):
                directory = directory_at(self.root, args['directory'])
                selected = args.get('pcd', '')
                pcd = (_regular(directory, within(directory, selected), MAX_STREAM_PCD_BYTES)
                       if selected else map_pcd(directory))
                if not pcd or pcd.suffix.lower() != '.pcd':
                    raise ValueError('Old PCD not found')
                pcd = _regular(directory, pcd, MAX_STREAM_PCD_BYTES)
                expected_map = pcd.resolve()
                active_map, source = directory.relative_to(self.root).as_posix(), 'pcd'
                cmd.append('map_path:=' + str(expected_map))
        self.ready, self.ready_at, self.costmap = False, 0., None
        self.started_ns = self.get_clock().now().nanoseconds
        self.initial_pending = expected_map is not None and mode != 'gps_navigation'
        self.initial_seen = False
        self.initial_stamp = self.started_ns if self.initial_pending else 0
        self.backend_state = ''
        self.incremental_status, self.incremental_status_at = {}, 0.
        self.proc = OwnedLaunch(cmd, self.workspace)
        self.mode, self.active_map, self.source, self.expected_map = mode, active_map, source, expected_map
        self.gps_road_alignment = gps_road_alignment
        if self.map_preview.file and expected_map and self.workspace / self.map_preview.file != expected_map:
            self.map_preview.clear()
        self.map_preview.set_gps_reference_origin(source == 'gps_road' or
                                                  (mode == 'network_nav' and source == 'pcd'))
        self.gps_task_key = self.gps_task_deadline = self.gps_task_status = None
        self.gps_task_status_at = 0.
        self.task_state, self.task_id, self.task_message = 'idle', '', 'Launch requested; waiting for readiness'
        self.save_state = 'idle'
        self.progress = {}
        return {'pid': self.proc.pid}

    def make_pose(self, pose, args):
        x, y, z = (number(args, key, 0. if key == 'z' else None) for key in ('x', 'y', 'z'))
        yaw = math.radians(number(args, 'yaw_deg', 0.))
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def validate_cell(self, x, y):
        msg = self.costmap
        if msg is None or time.monotonic() - self.costmap_at > 2.5:
            return  # Backend owns unknown-space and path feasibility policies.
        if msg.header.frame_id != self.frame:
            raise ValueError('Fresh global costmap frame mismatch')
        info = msg.info
        if info.resolution <= 0 or len(msg.data) != info.width * info.height:
            raise ValueError('Invalid fresh global costmap')
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        dx, dy = x-info.origin.position.x, y-info.origin.position.y
        ix = math.floor((math.cos(yaw)*dx + math.sin(yaw)*dy) / info.resolution)
        iy = math.floor((-math.sin(yaw)*dx + math.cos(yaw)*dy) / info.resolution)
        if not 0 <= ix < info.width or not 0 <= iy < info.height:
            raise ValueError('Goal outside current global costmap')
        if msg.data[iy * info.width + ix] >= 99:
            raise ValueError('Goal intersects hard obstacle in current global costmap')

    def check_map(self, args, callback):
        if self.expected_map is None or args.get('directory') != self.active_map:
            raise ValueError('Selected map does not match manager-owned map')
        client, key = ((self.map_param, 'map_path') if self.source == 'pcd'
                       else (self.grid_param, 'yaml_filename'))
        if not client.service_is_ready():
            raise ValueError('Localization map parameter service is not ready')
        req = GetParameters.Request(names=[key])
        self.task_state = 'checking'
        self.task_message = 'Checking actual localization map'
        self.param_future = client.call_async(req)

        def checked(future):
            self.param_future = None
            try:
                values = future.result().values
                if len(values) != 1 or values[0].type != 4 or Path(values[0].string_value).resolve() != self.expected_map:
                    raise ValueError('Active localization map differs from selection')
                if self.cancel_requested or not self.running() or self.stopping_at is not None:
                    self.finish('canceled', 'Request canceled before dispatch')
                else:
                    callback()
            except Exception as exc:
                self.finish('error', str(exc))
        self.param_future.add_done_callback(checked)

    def request_pose(self, args, initial):
        self.require_control(movement=not initial)
        self.require_running()
        self.require_idle()
        if initial and (self.mode not in ('network_nav', 'lidar_mapping') or self.expected_map is None or not self.initial_pose_ready()):
            raise ValueError('Initial pose is only for an existing localization map')
        if not initial and self.mode not in ('network_nav', 'gps_navigation'):
            raise ValueError('NavigateToPose unavailable in mapping mode')
        self.task_id = uuid.uuid4().hex
        self.cancel_requested = False
        self.progress = {}
        if initial:
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = self.frame
            self.make_pose(msg.pose.pose, args)
            for i, v in enumerate((.0625, .0625, .0625, .01, .01, .0676)):
                msg.pose.covariance[i*6+i] = v

            def publish():
                if not self.initial_pose_ready_for_publish():
                    raise ValueError('Initial pose subscriber is unavailable')
                msg.header.stamp = self.get_clock().now().to_msg()
                self.ready = False
                self.initial_pending = True
                self.initial_seen = False
                self.initial_stamp = Time.from_msg(msg.header.stamp).nanoseconds
                self.initial_pub.publish(msg)
                self.finish('idle', 'Initial pose published; wait for localization readiness')
            self.check_map(args, publish)
        else:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.frame
            self.make_pose(goal.pose.pose, args)
            def send():
                self.send_nav(goal)
            if self.mode == 'network_nav':
                self.check_map(args, send)
            else:
                send()
        return {'task_id': self.task_id}

    def send_nav(self, goal):
        if self.fresh_pose() is None or not self.nav.server_is_ready() or not self.follow.server_is_ready():
            raise ValueError('Fresh localization or navigation Action is not ready')
        if self.mode == 'network_nav':
            if not self.planner.server_is_ready():
                raise ValueError('Global planner Action is not ready')
            self.validate_cell(goal.pose.pose.position.x, goal.pose.pose.position.y)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.dispatch(self.nav, goal)

    def request_gps(self, args):
        return self.request_gps_task('single', [number(args, k) for k in
                                     ('latitude', 'longitude', 'altitude')])

    def gps_topic_ready(self):
        # A subscriber alone does not establish that the dispatcher is alive.
        return (self.gps_task_pub.get_subscription_count() > 0 and
                self.gps_task_status is not None and
                time.monotonic() - self.gps_task_status_at < 3.)

    def on_gps_task_status(self, msg):
        if not self.running() or self.mode != 'gps_navigation':
            return
        self.gps_task_status, self.gps_task_status_at = msg, time.monotonic()
        if self.gps_task_key and msg.task_id == str(self.gps_task_key[1]) and msg.progress > 0:
            self.progress = {'progress': int(msg.progress), 'phase': self.task_state}

    def on_gps_task_event(self, msg):
        if self.gps_task_key is None:
            return
        try:
            event = json.loads(msg.data)
            key = (int(event['task_id']), int(event['mission_seq_id']))
        except (ValueError, TypeError, KeyError, AttributeError):
            return
        if key != self.gps_task_key:
            return
        state = event.get('event')
        message = str(event.get('message', state))
        if state == 'rejected' and event.get('cancel'):
            # Rejecting cancellation does not prove the original task ended.
            self.task_message = 'Cancel rejected: ' + message
            return
        if state in ('accepted', 'executing'):
            if self.task_state == 'canceling':
                return
            self.gps_task_deadline = None
            self.task_state, self.task_message = 'active', message
            if self.cancel_requested:
                self.cancel()
        elif state in ('completed', 'failed', 'rejected'):
            if state != 'rejected':
                self.progress = {'progress': 100, 'phase': state}
            result = ('succeeded' if state == 'completed' else
                      'rejected' if state == 'rejected' else
                      'canceled' if message.startswith('canceled:') else 'aborted')
            self.finish(result, message)
        elif state == 'ownership_error':
            self.task_message = 'Task ownership uncertain; stop owned navigation: ' + message

    def request_gps_task(self, kind, values):
        self.require_control(movement=True)
        self.require_running()
        self.require_idle()
        if self.mode != 'gps_navigation' or self.fresh_pose() is None or not self.gps_param.service_is_ready():
            raise ValueError('GPS mode/localization/reference not ready')
        if not self.gps_topic_ready() or not self.nav.server_is_ready() or not self.follow.server_is_ready():
            raise ValueError('GPS task pipeline not ready')
        if self.gps_task_status.progress != 0:
            raise ValueError('Another ROS task is still active')
        # Keep the former UI patrol value (ordered multipoint) compatible.
        ids = {'single': 140, 'patrol_line': 141, 'multi_point': 145, 'patrol': 145}
        if (kind not in ids or not values or len(values) % 3 or
                (ids[kind] == 140 and len(values) != 3) or
                (ids[kind] == 141 and len(values) != 6)):
            raise ValueError('Invalid GPS task type or waypoint count')
        task_type = ids[kind]
        points = [coordinates(*values[i:i+3]) for i in range(0, len(values), 3)]
        # Task has a uint8 sequence; avoid zero, which legacy cancellation uses as a wildcard.
        self.gps_task_seq = self.gps_task_seq % 255 + 1
        seq = self.gps_task_seq
        self.task_id = str(seq)
        self.cancel_requested = False
        self.task_state, self.task_message = 'checking', 'Reading active GPS reference'
        self.progress = {}
        req = GetParameters.Request(names=[*REFERENCE_NAMES, 'goal_output_frame'])
        self.param_future = self.gps_param.call_async(req)
        def checked(future):
            self.param_future = None
            try:
                if self.cancel_requested or not self.running() or self.stopping_at is not None:
                    self.finish('canceled', 'GPS request canceled')
                    return
                origin = origin_from_parameters(future.result().values, self.gps_goal_frame)
                for point in points:
                    x, y, z = lla_to_enu(*point, *origin)
                    if not all(math.isfinite(v) for v in (x, y, z)) or math.hypot(x, y) > 5000:
                        raise ValueError('GPS request exceeds supported 5 km local projection')
                if (self.fresh_pose() is None or not self.gps_topic_ready() or
                        self.gps_task_status.progress != 0 or
                        not self.nav.server_is_ready() or not self.follow.server_is_ready()):
                    raise ValueError('Localization or GPS task pipeline no longer ready/idle')
                task = Task(task_id=task_type, mission_seq_id=seq,
                            waypoints=[value for point in points for value in point])
                self.gps_task_key = (task_type, seq)
                self.gps_task_deadline = time.monotonic() + 10.
                self.task_state, self.task_message = 'sending', 'Waiting for Task acceptance'
                self.gps_task_pub.publish(task)
            except Exception as exc:
                self.finish('error', str(exc))
        self.param_future.add_done_callback(checked)
        return {'task_id': self.task_id}

    def request_area(self, args):
        self.require_control(movement=True)
        self.require_running()
        self.require_idle()
        if self.mode != 'lidar_mapping' or not self.area.server_is_ready() or self.fresh_pose() is None:
            raise ValueError('Mapping AreaSearch Action/localization not ready')
        goal = AreaSearch.Goal()
        self.task_id = uuid.uuid4().hex
        goal.task_id = self.task_id
        goal.area.coordinate_mode = 1
        goal.area.center_enu.x, goal.area.center_enu.y = number(args, 'x'), number(args, 'y')
        goal.area.length_m, goal.area.width_m = number(args, 'length'), number(args, 'width')
        if not 0 < goal.area.length_m <= 1000 or not 0 < goal.area.width_m <= 1000:
            raise ValueError('Area dimensions must be within (0,1000] m')
        goal.area.yaw_deg = number(args, 'yaw_deg', 0.)
        self.cancel_requested = False
        self.progress = {}
        self.dispatch(self.area, goal)
        return {'task_id': self.task_id}

    def dispatch(self, client, goal):
        self.task_state, self.task_message = 'sending', 'Waiting for Action acceptance'
        try:
            future = client.send_goal_async(goal, feedback_callback=self.feedback)
        except Exception:
            self.finish('error', 'Action send failed')
            raise

        def accepted(response):
            try:
                handle = response.result()
                if not handle.accepted:
                    self.finish('rejected', 'Action server rejected goal')
                    return
                self._goal_handle = handle
                self.task_state, self.task_message = 'active', 'Action accepted'
                try:
                    handle.get_result_async().add_done_callback(self.completed)
                except Exception as exc:
                    self.task_message = 'Action accepted but result monitoring failed; stop owned stack: ' + str(exc)
                if self.cancel_requested or self.stopping_at is not None:
                    self.cancel()
            except Exception as exc:
                # An unknown acceptance response must not authorize a second goal.
                self.task_state = 'sending' if self._goal_handle is None else 'active'
                self.task_message = 'Action acceptance/result uncertain; stop owned stack: ' + str(exc)
        future.add_done_callback(accepted)

    def feedback(self, msg):
        value = msg.feedback
        if hasattr(value, 'distance_remaining'):
            distance = float(value.distance_remaining)
            self.progress = {'distance_remaining': distance if math.isfinite(distance) else None}
        elif hasattr(value, 'progress'):
            progress = float(value.progress)
            self.progress = {'progress': progress if math.isfinite(progress) else None,
                             'phase': str(value.phase)}

    def completed(self, response):
        try:
            result = response.result()
            state = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled',
                     GoalStatus.STATUS_ABORTED: 'aborted'}.get(result.status, 'error')
            if hasattr(result.result, 'success') and not result.result.success and state == 'succeeded':
                state = 'aborted'
            if self.mode == 'gps_navigation' and state == 'succeeded':
                self.progress = {'progress': 100, 'phase': 'completed'}
            self.finish(state, str(getattr(result.result, 'message', state)))
            if self.mode == 'lidar_mapping' and state == 'succeeded' and not self.stop_requested and not self.saving:
                self.save(False)
        except Exception as exc:
            self.finish('error', str(exc))

    def finish(self, state, message):
        self._goal_handle = None
        self.gps_task_key = self.gps_task_deadline = None
        self.task_state, self.task_message = state, message
        self.cancel_requested = False
        if self.stop_requested and self.running() and self.stopping_at is None:
            self.stop_requested = False
            try:
                if self.mode == 'lidar_mapping':
                    self.save(True)
                else:
                    self.request_stop_stack()
            except Exception as exc:
                self.task_message = 'Stop incomplete: ' + str(exc)

    def cancel(self):
        self.cancel_requested = True
        if self.gps_task_key is not None:
            if self.task_state == 'sending':
                # Wait for acceptance before canceling; ROS topic delivery is asynchronous.
                return
            if self.task_state == 'canceling':
                return
            task_type, seq = self.gps_task_key
            self.task_state = 'canceling'
            self.gps_task_deadline = time.monotonic() + 10.
            self.gps_task_pub.publish(Task(task_id=task_type, mission_seq_id=seq, cancel=True))
            return
        if self._goal_handle is not None:
            if self.task_state == 'canceling':
                return
            self.task_state = 'canceling'
            def canceled(future):
                try:
                    if not future.result().goals_canceling and self._goal_handle is not None:
                        self.task_message = 'Cancel rejected; wait for terminal result or stop owned stack'
                        self.task_state = 'active'
                except Exception as exc:
                    self.task_message = 'Cancel response error: ' + str(exc)
            self._goal_handle.cancel_goal_async().add_done_callback(canceled)
        elif self.task_state not in BUSY:
            self.cancel_requested = False

    def save(self, stop_after):
        if self.mode != 'lidar_mapping':
            raise ValueError('仅激光建图模式可保存 PCD')
        if self.saving:
            raise ValueError('正在保存 PCD，请等待完成')
        if self.task_state in BUSY:
            raise ValueError(f'任务状态为 {self.task_state}，请等待任务结束或取消完成')
        if not self.save_client.service_is_ready():
            raise ValueError(f'保存服务 /{self.ns}/optimize_and_save_map 未就绪，请检查 lio_backend')
        self.saving, self.save_state = True, 'saving'
        def saved(response):
            self.saving = False
            try:
                result = response.result()
                self.save_state = 'saved' if result.success else 'failed'
                self.task_message = result.message
                if result.success and stop_after:
                    self.begin_stop()
            except Exception as exc:
                self.save_state = 'failed'
                self.task_message = 'Save failed: ' + str(exc)
        try:
            future = self.save_client.call_async(Trigger.Request())
        except Exception as exc:
            self.saving, self.save_state = False, 'failed'
            self.task_message = '发送保存请求失败: ' + str(exc)
            raise
        future.add_done_callback(saved)

    def begin_stop(self):
        if self.proc is not None and self.stopping_at is None:
            self.stopping_at = time.monotonic()
            self.ready = False
            # Invalidate before canceling: a queued response from an old launch
            # must never stop a subsequently started navigation mode.
            future, self.localization_clear_future = self.localization_clear_future, None
            self.localization_clear_deadline = None
            if future is not None and not future.done():
                future.cancel()
            self.proc.send(signal.SIGINT)
            self.task_message = 'Stopping manager-owned launch group'

    def finish_localization_clear(self, warning=None):
        if warning:
            self.get_logger().warning(warning + '; stopping owned navigation anyway')
        else:
            self.backend_state = 'localization_cleared'
        self.stop_requested = False
        self.begin_stop()
        if warning:
            self.task_message += '; ' + warning

    def request_stop_stack(self):
        if self.proc is None or self.stopping_at is not None:
            return
        # Revoke the PCD correction if possible, but never make shutdown
        # depend on an optional service owned by the very stack being stopped.
        if self.mode == 'network_nav' and self.source == 'pcd':
            self.stop_requested = True
            self.ready = False
            if self.localization_clear_future is not None:
                return
            if not self.clear_localization_client.service_is_ready():
                self.finish_localization_clear('LIO clear_localization service unavailable')
                return
            try:
                future = self.clear_localization_client.call_async(Trigger.Request())
                self.localization_clear_future = future
                self.localization_clear_deadline = time.monotonic() + 2.0
            except Exception as exc:
                self.finish_localization_clear('Failed to request localization clear: ' + str(exc))
                return
            self.task_message = 'Stopping: clearing LIO localization (up to 2 s)'

            def cleared(result_future):
                if self.localization_clear_future is not result_future:
                    return
                self.localization_clear_future = None
                self.localization_clear_deadline = None
                try:
                    result = result_future.result()
                    warning = None if result.success else 'Localization clear failed: ' + result.message
                except Exception as exc:
                    warning = 'Localization clear response failed: ' + str(exc)
                self.finish_localization_clear(warning)
            future.add_done_callback(cleared)
            return
        self.begin_stop()

    def check_localization_clear_timeout(self):
        if (self.localization_clear_deadline is not None
                and time.monotonic() >= self.localization_clear_deadline):
            self.finish_localization_clear('LIO clear_localization timed out after 2 s')

    def stop(self, discard=False):
        self.require_control()
        self.require_running()
        if discard:
            self.stop_requested = True
            self.cancel()
            if self.task_state not in BUSY:
                self.stop_requested = False
                self.request_stop_stack()
        elif self.saving:
            raise ValueError('Wait for map save or explicitly stop without saving')
        elif self.task_state in BUSY:
            self.stop_requested = True
            self.cancel()
        elif self.mode == 'lidar_mapping':
            self.save(True)
        else:
            self.request_stop_stack()

    def tick(self):
        self.check_localization_clear_timeout()
        if (self.gps_task_key is not None and self.gps_task_deadline is not None
                and time.monotonic() >= self.gps_task_deadline):
            # Missing feedback is not proof of completion. Keep the task slot
            # locked; an explicitly requested stop may tear down owned navigation.
            self.task_message = 'Task feedback timeout; stop owned navigation to recover'
            if self.stop_requested:
                self.stop_requested = False
                self.begin_stop()
        if self.proc is not None:
            if self.proc.leader_exited() and self.stopping_at is None:
                # Launch can exit before a controller/SLAM child does. Keep
                # ownership and run the same stop sequence before releasing it.
                self.begin_stop()
            if self.stopping_at is not None and not self.proc.group_alive():
                rc = self.proc.reap()
                self.proc = None
                self.mode = self.source = self.active_map = ''
                self.expected_map = None
                self.initial_pending = False
                self.initial_seen = False
                self.initial_stamp = 0
                self.ready, self.ready_at = False, 0.
                self.backend_state = ''
                self.incremental_status, self.incremental_status_at = {}, 0.
                self.costmap, self.costmap_at = None, 0.
                self.stopping_at = None
                self.stop_requested = False
                self.task_message = 'Owned launch exited: ' + str(rc)
                # Do not allow a new launch while unresolved ROS requests remain.
                if self.gps_task_key is not None:
                    self.finish('aborted', 'Owned navigation exited before Task terminal feedback')
                elif self.task_state in BUSY:
                    self.cancel_requested = True
            elif self.stopping_at is not None:
                elapsed = time.monotonic() - self.stopping_at
                if elapsed > 15:
                    self.proc.send(signal.SIGKILL)
                elif elapsed > 8:
                    self.proc.send(signal.SIGTERM)
        self.status_pub.publish(String(data=json.dumps(self.status(), allow_nan=False)))
        if self.task_message != self.last_log:
            self.last_log = self.task_message
            self.log_pub.publish(String(data=json.dumps({'level': 'error' if self.task_state in ('error', 'aborted') else 'info', 'message': self.last_log})))

    def close(self):
        try:
            if self.proc is not None:
                if not self.proc.shutdown():
                    print('Owned launch group did not exit: ' + str(self.proc.pid),
                          file=sys.stderr, flush=True)
                else:
                    self.proc = None
        finally:
            try:
                self.map_preview.close()
            finally:
                os.close(self.lock_fd)


def main():
    rclpy.init()
    node = Manager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

