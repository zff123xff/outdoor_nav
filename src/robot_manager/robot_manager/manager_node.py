"""Robot-side lifecycle, task and map-management API for Foxglove."""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from task_interfaces.action import AreaSearch
from task_interfaces.msg import SearchArea
from task_interfaces.srv import (
    CancelTask, ListMaps, LoadEditableMap, LoadRoadNetwork, ManagerStatus,
    SaveEditableMap, SaveMap, SaveRoadNetwork, SendGoal, SendGpsGoal,
    SetInitialPose, StartAreaSearch, StartMode, StopMode,
)

from .contracts import (
    encode_pgm, list_map_entries, occupancy_from_pgm, parse_pgm,
    pgm_from_occupancy, resolve_project_path, validate_road_graph,
)


class RobotManager(Node):
    """Expose bounded operations; never expose arbitrary shell execution."""

    def __init__(self) -> None:
        super().__init__('robot_manager')
        self.declare_parameter('project_root', os.environ.get('OUTDOOR_NAV_ROOT', os.getcwd()))
        self.declare_parameter('navigation_params_file', '')
        self.declare_parameter('launch_executable', 'ros2')
        self.declare_parameter('max_editable_map_cells', 16_000_000)
        self.project_root = Path(self.get_parameter('project_root').value).expanduser().resolve()
        self.params_file = str(self.get_parameter('navigation_params_file').value)
        self.launch_executable = str(self.get_parameter('launch_executable').value)
        self.max_editable_map_cells = int(self.get_parameter('max_editable_map_cells').value)
        self.namespace = self.get_namespace().strip('/')
        self.map_frame = f'{self.namespace}/map' if self.namespace else 'map'
        self._group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._launch_process: subprocess.Popen[str] | None = None
        self._launch_mode = ''
        self._launch_reader: threading.Thread | None = None
        self._last_launch_message = ''
        self._backend_status = ''
        self._goal_handle = None
        self._area_goal_handle = None
        self._last_costmap: OccupancyGrid | None = None
        self._last_costmap_time = 0.0
        self._last_static_map: OccupancyGrid | None = None
        self._last_live_map: OccupancyGrid | None = None
        self._last_live_map_time = 0.0

        self.status_pub = self.create_publisher(String, 'manager/status', 10)
        self.log_pub = self.create_publisher(String, 'manager/log', 50)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.gps_goal_pub = self.create_publisher(NavSatFix, 'gp_goal', 10)
        self.create_subscription(String, 'backend_status', self._backend_status_callback, 10)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 self._costmap_callback, 1)
        self.create_subscription(OccupancyGrid, 'map', self._static_map_callback, 1)
        self.create_subscription(OccupancyGrid, 'slam/occupancy_grid',
                                 self._live_map_callback, 1)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.nav_action = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                       callback_group=self._group)
        self.area_action = ActionClient(self, AreaSearch, 'area_search',
                                        callback_group=self._group)
        self.save_client = self.create_client(Trigger, 'optimize_and_save_map',
                                              callback_group=self._group)

        services = [
            (ManagerStatus, 'manager/get_status', self._get_status),
            (ListMaps, 'manager/list_maps', self._list_maps),
            (StartMode, 'manager/start_mode', self._start_mode),
            (StopMode, 'manager/stop_mode', self._stop_mode),
            (SetInitialPose, 'manager/set_initial_pose', self._set_initial_pose),
            (SendGoal, 'manager/send_goal', self._send_goal),
            (SendGpsGoal, 'manager/send_gps_goal', self._send_gps_goal),
            (StartAreaSearch, 'manager/start_area_search', self._start_area_search),
            (CancelTask, 'manager/cancel_task', self._cancel_task),
            (SaveMap, 'manager/save_map', self._save_map),
            (LoadEditableMap, 'manager/load_editable_map', self._load_editable_map),
            (SaveEditableMap, 'manager/save_editable_map', self._save_editable_map),
            (LoadRoadNetwork, 'manager/load_road_network', self._load_road_network),
            (SaveRoadNetwork, 'manager/save_road_network', self._save_road_network),
        ]
        self._services = [
            self.create_service(kind, name, callback, callback_group=self._group)
            for kind, name, callback in services
        ]
        self.create_timer(0.5, self._refresh_status)
        self._publish_status()
        self.get_logger().info(
            f'Robot manager ready: namespace=/{self.namespace}, project_root={self.project_root}')

    def _emit_log(self, level: str, message: str) -> None:
        payload = {'stamp_unix': time.time(), 'level': level, 'message': str(message)[:4000]}
        self.log_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        if level == 'error':
            self.get_logger().error(str(message))
        elif level == 'warning':
            self.get_logger().warning(str(message))
        else:
            self.get_logger().info(str(message))

    def _backend_status_callback(self, msg: String) -> None:
        self._backend_status = msg.data.strip()
        self._publish_status()

    def _costmap_callback(self, msg: OccupancyGrid) -> None:
        self._last_costmap = msg
        self._last_costmap_time = time.monotonic()

    def _static_map_callback(self, msg: OccupancyGrid) -> None:
        self._last_static_map = msg

    def _live_map_callback(self, msg: OccupancyGrid) -> None:
        self._last_live_map = msg
        self._last_live_map_time = time.monotonic()

    def _running_process(self) -> subprocess.Popen[str] | None:
        process = self._launch_process
        if process is not None and process.poll() is not None:
            self._launch_process = None
            self._launch_mode = ''
            self._last_launch_message = f'launch exited with code {process.returncode}'
        return self._launch_process

    def _publish_status(self) -> None:
        process = self._running_process()
        payload = {
            'namespace': self.namespace,
            'active_mode': self._launch_mode,
            'mode_running': process is not None,
            'launch_pid': process.pid if process is not None else 0,
            'localization_status': self._backend_status,
            'initial_pose_ready': self._initial_pose_ready(),
            'last_message': self._last_launch_message,
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _refresh_status(self) -> None:
        self._publish_status()

    def _get_status(self, _request, response):
        process = self._running_process()
        response.success = True
        response.message = self._last_launch_message or 'ok'
        response.active_mode = self._launch_mode
        response.mode_running = process is not None
        response.launch_pid = process.pid if process is not None else 0
        response.localization_status = self._backend_status
        response.initial_pose_ready = self._initial_pose_ready()
        response.project_root = str(self.project_root)
        return response

    def _resolve(self, relative: str, must_exist: bool = False) -> Path:
        return resolve_project_path(self.project_root, relative or '.', must_exist=must_exist)

    def _list_maps(self, request, response):
        try:
            directory = self._resolve(request.relative_directory or '.', must_exist=True)
            entries = list_map_entries(self.project_root, request.relative_directory or '.')
            response.success = True
            response.message = 'ok'
            response.current_directory = str(directory.relative_to(self.project_root))
            response.directories = entries['directories']
            response.pcd_files = entries['pcd_files']
            response.tomogram_files = entries['tomogram_files']
            response.yaml_files = entries['yaml_files']
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.current_directory = ''
            response.directories = []
            response.pcd_files = []
            response.tomogram_files = []
            response.yaml_files = []
        return response

    def _start_mode(self, request, response):
        mode = request.mode.strip()
        if mode not in ('gps_navigation', 'lidar_mapping', 'network_nav'):
            response.success = False
            response.message = 'mode must be gps_navigation, lidar_mapping or network_nav'
            return response
        with self._lock:
            if self._running_process() is not None:
                response.success = False
                response.message = f'{self._launch_mode} is already running; stop it before switching modes'
                response.active_mode = self._launch_mode
                response.launch_pid = self._launch_process.pid if self._launch_process else 0
                return response
            args = [
                self.launch_executable, 'launch', 'robot_launch', 'real.launch.py',
                f'nav_mode:={mode}', f'robot_namespace:={self.namespace}',
                'use_go2w_driver:=false', 'use_mid360:=false', 'use_mavros:=false', 'use_foxglove:=false',
                'use_sim_time:=false',
            ]
            if self.params_file:
                args.append(f'params_file:={self.params_file}')
            try:
                if mode == 'lidar_mapping':
                    if not request.map_output_dir.strip():
                        raise ValueError('lidar_mapping requires map_output_dir')
                    output_dir = self._resolve(request.map_output_dir, must_exist=False)
                    output_dir.mkdir(parents=True, exist_ok=True)
                    args.extend([
                        f'map_output_dir:={output_dir}',
                        f'enable_area_search:={str(bool(request.enable_area_search)).lower()}',
                        f'pcd_only:={str(bool(request.pcd_only)).lower()}',
                    ])
                    if request.old_map_path.strip():
                        old_map = self._resolve(request.old_map_path, must_exist=True)
                        if not old_map.is_file() or old_map.suffix.lower() != '.pcd':
                            raise ValueError('old_map_path must identify an existing PCD file')
                        args.append(f'map_path:={old_map}')
                elif mode == 'network_nav':
                    if not request.map_directory.strip():
                        raise ValueError('network_nav requires map_directory')
                    directory = self._resolve(request.map_directory, must_exist=True)
                    if not directory.is_dir():
                        raise ValueError('map_directory must be a directory')
                    source = request.map_source.strip().lower() or 'auto'
                    if source not in ('auto', 'pcd', 'grid'):
                        raise ValueError('map_source must be auto, pcd or grid')
                    args.extend([f'map_directory:={directory}', f'map_source:={source}'])
                    if request.pcd_path.strip():
                        pcd = self._resolve(request.pcd_path, must_exist=True)
                        if not pcd.is_file() or pcd.suffix.lower() != '.pcd':
                            raise ValueError('pcd_path must identify an existing PCD file')
                        args.append(f'map_path:={pcd}')
                    if request.tomogram_path.strip():
                        tomogram = self._resolve(request.tomogram_path, must_exist=True)
                        if not tomogram.is_file() or tomogram.suffix.lower() != '.pickle':
                            raise ValueError('tomogram_path must identify an existing .pickle file')
                        args.append(f'tomogram_path:={tomogram}')
                environment = os.environ.copy()
                environment['OUTDOOR_NAV_ROOT'] = str(self.project_root)
                environment['PYTHONUNBUFFERED'] = '1'
                process = subprocess.Popen(
                    args, cwd=str(self.project_root), env=environment,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, bufsize=1, start_new_session=True)
                self._launch_process = process
                self._launch_mode = mode
                self._last_launch_message = 'navigation launch started'
                self._launch_reader = threading.Thread(
                    target=self._read_launch_output, args=(process,), daemon=True)
                self._launch_reader.start()
                response.success = True
                response.message = 'launch process started; node readiness is reported separately'
                response.active_mode = mode
                response.launch_pid = process.pid
                self._emit_log('info', f'started {mode}, launch_pid={process.pid}')
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.active_mode = ''
                response.launch_pid = 0
        self._publish_status()
        return response

    def _read_launch_output(self, process: subprocess.Popen[str]) -> None:
        try:
            if process.stdout is None:
                return
            for line in process.stdout:
                line = line.rstrip()
                if line:
                    self._last_launch_message = line[-1000:]
                    self._emit_log('info', line)
        except (OSError, ValueError):
            pass

    def _stop_process(self) -> tuple[bool, str]:
        process = self._running_process()
        if process is None:
            self._launch_mode = ''
            return True, 'no navigation launch is running'
        for sig, timeout in ((signal.SIGINT, 12.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                continue
        stopped = process.poll() is not None
        if stopped:
            self._launch_process = None
            self._launch_mode = ''
            return True, 'navigation launch stopped'
        return False, 'navigation launch did not exit after SIGINT/SIGTERM/SIGKILL'

    def _stop_mode(self, request, response):
        if request.save_mapping and self._launch_mode == 'lidar_mapping':
            ok, message = self._call_save_service(timeout_sec=20.0)
            if not ok:
                response.success = False
                response.message = f'map save failed; mapping remains active: {message}'
                return response
        self._cancel_active_goal()
        with self._lock:
            ok, message = self._stop_process()
        response.success = ok
        response.message = message
        self._last_launch_message = message
        self._emit_log('info' if ok else 'error', message)
        self._publish_status()
        return response

    def _initial_pose_ready(self) -> bool:
        topic = f'/{self.namespace}/initialpose' if self.namespace else '/initialpose'
        status_topic = f'/{self.namespace}/backend_status' if self.namespace else '/backend_status'
        try:
            initial_subscribers = self.count_subscribers(topic)
            backend_publishers = self.count_publishers(status_topic)
            amcl_ready = initial_subscribers > 0 and any(
                endpoint.node_name == 'amcl'
                for endpoint in self.get_subscriptions_info_by_topic(topic))
        except Exception:
            return False
        if initial_subscribers <= 0:
            return False
        if backend_publishers == 0:
            return amcl_ready
        allowed = {
            'waiting_initialpose', 'localization_committed', 'localization_failed',
            'localization_rejected', 'localization_rejected_initialpose_range',
        }
        return backend_publishers == 1 and not amcl_ready and self._backend_status in allowed

    def _set_initial_pose(self, request, response):
        pose = request.pose
        if pose.header.frame_id and pose.header.frame_id != self.map_frame:
            response.success = False
            response.message = f'pose frame must be {self.map_frame}'
            return response
        pose_values = (
            pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z,
            pose.pose.pose.orientation.x, pose.pose.pose.orientation.y,
            pose.pose.pose.orientation.z, pose.pose.pose.orientation.w,
        )
        if any(not math.isfinite(value) for value in pose_values) or any(
                not math.isfinite(value) for value in pose.pose.covariance):
            response.success = False
            response.message = 'initial pose and covariance must contain only finite values'
            return response
        q = pose.pose.pose.orientation
        q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if q_norm < 1e-6:
            response.success = False
            response.message = 'initial pose orientation quaternion is invalid'
            return response
        q.x /= q_norm; q.y /= q_norm; q.z /= q_norm; q.w /= q_norm
        if not self._initial_pose_ready():
            response.success = False
            response.message = 'localization backend is not ready for an initial-pose request'
            return response
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        self.initial_pose_pub.publish(pose)
        response.success = True
        response.message = 'initial pose published; localization success must be confirmed from backend status'
        self._emit_log('info', response.message)
        return response

    def _goal_cell_is_free(self, goal: PoseStamped) -> tuple[bool, str]:
        now = time.monotonic()
        grid = None
        if self._last_costmap is not None and now - self._last_costmap_time <= 2.5:
            grid = self._last_costmap
        elif self._last_static_map is not None:
            grid = self._last_static_map
        elif self._last_live_map is not None and now - self._last_live_map_time <= 2.5:
            grid = self._last_live_map
        if grid is None:
            return False, 'no fresh costmap or matching known occupancy grid is available'
        if grid.header.frame_id and grid.header.frame_id != self.map_frame:
            return False, f'grid frame {grid.header.frame_id} does not match {self.map_frame}'
        info = grid.info
        if (info.width == 0 or info.height == 0 or not math.isfinite(info.resolution) or
                info.resolution <= 0.0 or len(grid.data) != info.width * info.height):
            return False, 'occupancy grid metadata or data length is invalid'
        origin_values = (info.origin.position.x, info.origin.position.y,
                         info.origin.orientation.x, info.origin.orientation.y,
                         info.origin.orientation.z, info.origin.orientation.w)
        if any(not math.isfinite(value) for value in origin_values):
            return False, 'occupancy grid origin contains non-finite values'
        yaw = math.atan2(2.0 * (info.origin.orientation.w * info.origin.orientation.z +
                                info.origin.orientation.x * info.origin.orientation.y),
                         1.0 - 2.0 * (info.origin.orientation.y ** 2 +
                                     info.origin.orientation.z ** 2))
        dx = goal.pose.position.x - info.origin.position.x
        dy = goal.pose.position.y - info.origin.position.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        ix = math.floor(local_x / info.resolution)
        iy = math.floor(local_y / info.resolution)
        if ix < 0 or iy < 0 or ix >= info.width or iy >= info.height:
            return False, 'goal is outside the available occupancy grid'
        index = iy * info.width + ix
        if index >= len(grid.data):
            return False, 'occupancy grid data is incomplete'
        value = int(grid.data[index])
        if value < 0 or value == 255:
            if self.allow_unknown_goal_cells:
                return True, 'goal cell is unknown; accepted because allow_unknown_goal_cells is enabled'
            return False, 'goal cell is unknown and allow_unknown_goal_cells is disabled'
        if value >= 80:
            return False, f'goal cell is high-cost (occupancy={value})'
        return True, f'goal cell is traversable (occupancy={value})'

    def _send_goal(self, request, response):
        if self._launch_mode != 'network_nav' or self._running_process() is None:
            response.success = False
            response.message = 'map-frame navigation is not running'
            response.request_id = ''
            return response
        goal = request.goal
        if goal.header.frame_id != self.map_frame:
            response.success = False
            response.message = f'goal frame must be {self.map_frame}'
            response.request_id = ''
            return response
        pose_values = (
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z,
            goal.pose.orientation.x, goal.pose.orientation.y,
            goal.pose.orientation.z, goal.pose.orientation.w,
        )
        if any(not math.isfinite(value) for value in pose_values):
            response.success = False
            response.message = 'goal pose must contain only finite values'
            response.request_id = ''
            return response
        q = goal.pose.orientation
        q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if q_norm < 1e-6:
            response.success = False
            response.message = 'goal orientation quaternion is invalid'
            response.request_id = ''
            return response
        q.x /= q_norm; q.y /= q_norm; q.z /= q_norm; q.w /= q_norm
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, f'{self.namespace}/base_link',
                                                        rclpy.time.Time())
            stamp = transform.header.stamp.sec * 1000000000 + transform.header.stamp.nanosec
            age_sec = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp <= 0 or age_sec < -0.2 or age_sec > 1.0:
                raise RuntimeError(f'map-to-base_link TF is stale (age={age_sec:.3f}s)')
        except Exception as exc:
            response.success = False
            response.message = f'fresh map-to-base_link TF is unavailable: {exc}'
            response.request_id = ''
            return response
        free, reason = self._goal_cell_is_free(goal)
        if not free:
            response.success = False
            response.message = reason
            response.request_id = ''
            return response
        if not self.nav_action.wait_for_server(timeout_sec=0.2):
            response.success = False
            response.message = 'NavigateToPose action server is not ready'
            response.request_id = ''
            return response
        goal.header.stamp = self.get_clock().now().to_msg()
        future = self.nav_action.send_goal_async(goal, feedback_callback=self._nav_feedback)
        future.add_done_callback(self._nav_goal_response)
        response.success = True
        response.message = 'goal request submitted; acceptance and result will appear in manager/status'
        response.request_id = uuid.uuid4().hex
        return response

    def _nav_feedback(self, feedback_message) -> None:
        feedback = feedback_message.feedback
        distance = getattr(feedback, 'distance_remaining', None)
        self._emit_log('info', f'NavigateToPose feedback distance_remaining={distance}')

    def _nav_goal_response(self, future) -> None:
        try:
            handle = future.result()
            if not handle.accepted:
                self._emit_log('warning', 'NavigateToPose goal rejected')
                return
            self._goal_handle = handle
            self._emit_log('info', 'NavigateToPose goal accepted')
            handle.get_result_async().add_done_callback(self._nav_result)
        except Exception as exc:
            self._emit_log('error', f'NavigateToPose response failed: {exc}')

    def _nav_result(self, future) -> None:
        try:
            result = future.result()
            self._emit_log('info', f'NavigateToPose finished with action status={result.status}')
        except Exception as exc:
            self._emit_log('error', f'NavigateToPose result failed: {exc}')
        self._goal_handle = None

    def _send_gps_goal(self, request, response):
        if self._launch_mode != 'gps_navigation' or self._running_process() is None:
            response.success = False
            response.message = 'GPS navigation is not running'
            return response
        if (not math.isfinite(request.latitude) or not -90.0 <= request.latitude <= 90.0 or
                not math.isfinite(request.longitude) or not -180.0 <= request.longitude <= 180.0 or
                not math.isfinite(request.altitude)):
            response.success = False
            response.message = 'latitude, longitude or altitude is invalid'
            return response
        goal = NavSatFix()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'gps'
        goal.latitude = request.latitude
        goal.longitude = request.longitude
        goal.altitude = request.altitude
        self.gps_goal_pub.publish(goal)
        response.success = True
        response.message = 'GPS goal published to gp_goal'
        return response

    def _start_area_search(self, request, response):
        if self._launch_mode != 'lidar_mapping' or self._running_process() is None:
            response.success = False
            response.message = 'LiDAR mapping mode is not running'
            response.task_id = ''
            return response
        values = (request.center_x, request.center_y, request.length_m, request.width_m, request.yaw_deg)
        if any(not math.isfinite(value) for value in values) or request.length_m <= 0 or request.width_m <= 0:
            response.success = False
            response.message = 'area-search geometry is invalid'
            response.task_id = ''
            return response
        if not self.area_action.wait_for_server(timeout_sec=0.2):
            response.success = False
            response.message = 'area_search action server is not ready'
            response.task_id = ''
            return response
        task_id = uuid.uuid4().hex
        goal = AreaSearch.Goal()
        goal.task_id = task_id
        goal.area.coordinate_mode = SearchArea.COORDINATE_ENU
        goal.area.center_enu.x = request.center_x
        goal.area.center_enu.y = request.center_y
        goal.area.center_enu.z = 0.0
        goal.area.length_m = request.length_m
        goal.area.width_m = request.width_m
        goal.area.yaw_deg = request.yaw_deg
        future = self.area_action.send_goal_async(goal, feedback_callback=self._area_feedback)
        future.add_done_callback(self._area_goal_response)
        response.success = True
        response.message = 'area-search request submitted'
        response.task_id = task_id
        return response

    def _area_feedback(self, feedback_message) -> None:
        feedback = feedback_message.feedback
        self._emit_log('info', f'AreaSearch progress={feedback.progress:.1f}% phase={feedback.phase}')

    def _area_goal_response(self, future) -> None:
        try:
            handle = future.result()
            if not handle.accepted:
                self._emit_log('warning', 'AreaSearch goal rejected')
                return
            self._area_goal_handle = handle
            self._emit_log('info', 'AreaSearch goal accepted')
            handle.get_result_async().add_done_callback(self._area_result)
        except Exception as exc:
            self._emit_log('error', f'AreaSearch response failed: {exc}')

    def _area_result(self, future) -> None:
        try:
            wrapped = future.result()
            self._emit_log('info', f'AreaSearch finished success={wrapped.result.success}: {wrapped.result.message}')
        except Exception as exc:
            self._emit_log('error', f'AreaSearch result failed: {exc}')
        self._area_goal_handle = None

    def _cancel_active_goal(self) -> None:
        for handle in (self._goal_handle, self._area_goal_handle):
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self._emit_log('warning', f'goal cancel request failed: {exc}')
        self._goal_handle = None
        self._area_goal_handle = None

    def _cancel_task(self, _request, response):
        if self._goal_handle is None and self._area_goal_handle is None:
            response.success = False
            response.message = 'no active task handle is known'
            return response
        self._cancel_active_goal()
        response.success = True
        response.message = 'cancel request submitted'
        return response

    def _call_save_service(self, timeout_sec: float = 15.0) -> tuple[bool, str]:
        if not self.save_client.wait_for_service(timeout_sec=1.0):
            return False, 'optimize_and_save_map service is unavailable'
        future = self.save_client.call_async(Trigger.Request())
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(timeout_sec):
            return False, 'map-save service timed out'
        try:
            result = future.result()
            return bool(result.success), str(result.message)
        except Exception as exc:
            return False, str(exc)

    def _save_map(self, _request, response):
        if self._launch_mode != 'lidar_mapping' or self._running_process() is None:
            response.success = False
            response.message = 'LiDAR mapping mode is not running'
            return response
        ok, message = self._call_save_service()
        response.success = ok
        response.message = message
        self._emit_log('info' if ok else 'error', f'map save: {message}')
        return response

    def _load_editable_map(self, request, response):
        try:
            directory = self._resolve(request.relative_directory, must_exist=True)
            yaml_path = directory / 'map.yaml'
            if not yaml_path.is_file():
                raise ValueError('selected map directory does not contain map.yaml')
            yaml_path.resolve(strict=True).relative_to(directory)
            yaml_text = yaml_path.read_text(encoding='utf-8')
            metadata = yaml.safe_load(yaml_text) or {}
            image_name = str(metadata.get('image', '')).strip()
            if not image_name:
                raise ValueError('map.yaml does not contain image')
            image_path = (directory / image_name).resolve(strict=True)
            image_path.relative_to(directory)
            if image_path.suffix.lower() != '.pgm':
                raise ValueError('editable raster maps currently require a PGM image')
            width, height, maxval, pixels = parse_pgm(image_path)
            count = width * height
            if count > self.max_editable_map_cells:
                raise ValueError(f'map exceeds max_editable_map_cells={self.max_editable_map_cells}')
            resolution = float(metadata['resolution'])
            origin = metadata.get('origin', [0.0, 0.0, 0.0])
            if not math.isfinite(resolution) or resolution <= 0.0 or len(origin) != 3 or not all(math.isfinite(float(v)) for v in origin):
                raise ValueError('map.yaml resolution/origin is invalid')
            negate = int(metadata.get('negate', 0))
            occupied = float(metadata.get('occupied_thresh', 0.65))
            free = float(metadata.get('free_thresh', 0.196))
            if negate not in (0, 1) or not math.isfinite(occupied) or not math.isfinite(free) or not 0.0 <= free < occupied <= 1.0:
                raise ValueError('map.yaml negate/occupancy thresholds are invalid')
            occupancy = occupancy_from_pgm(width, height, pixels, maxval, negate, occupied, free)
            grid = OccupancyGrid()
            grid.header.frame_id = self.map_frame
            grid.header.stamp = self.get_clock().now().to_msg()
            grid.info.resolution = resolution
            grid.info.width = width
            grid.info.height = height
            grid.info.origin.position.x = float(origin[0])
            grid.info.origin.position.y = float(origin[1])
            grid.info.origin.orientation.z = math.sin(float(origin[2]) / 2.0)
            grid.info.origin.orientation.w = math.cos(float(origin[2]) / 2.0)
            grid.data = occupancy
            mask = [255] * count
            keepout_path = directory / 'keepout.pgm'
            if keepout_path.is_file():
                keepout_path.resolve(strict=True).relative_to(directory)
                kw, kh, km, kp = parse_pgm(keepout_path)
                if (kw, kh) != (width, height):
                    raise ValueError('keepout.pgm dimensions do not match map image')
                for map_y in range(height):
                    image_y = height - 1 - map_y
                    for x in range(width):
                        mask[map_y * width + x] = 0 if kp[image_y * width + x] <= max(1, km // 12) else 255
            response.success = True
            response.message = 'map loaded'
            response.map = grid
            response.keepout_mask = mask
            response.yaml_text = yaml_text
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.map = OccupancyGrid()
            response.keepout_mask = []
            response.yaml_text = ''
        return response

    def _save_editable_map(self, request, response):
        output = None
        try:
            source = self._resolve(request.relative_directory, must_exist=True)
            if not source.is_dir():
                raise ValueError('relative_directory must be a map directory')
            name = request.output_name.strip()
            if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]{0,63}', name) or name in ('.', '..'):
                raise ValueError('output_name must be a simple 1-64 character folder name')
            grid = request.map
            if grid.header.frame_id != self.map_frame:
                raise ValueError(f'map frame must be {self.map_frame}')
            width, height = int(grid.info.width), int(grid.info.height)
            count = width * height
            if width <= 0 or height <= 0 or count > self.max_editable_map_cells:
                raise ValueError('edited map dimensions are invalid or too large')
            if len(grid.data) != count or len(request.keepout_mask) not in (0, count):
                raise ValueError('edited map or keepout mask length does not match dimensions')
            if not math.isfinite(grid.info.resolution) or grid.info.resolution <= 0:
                raise ValueError('edited map resolution must be positive')
            origin_values = (grid.info.origin.position.x, grid.info.origin.position.y,
                             grid.info.origin.position.z, grid.info.origin.orientation.x,
                             grid.info.origin.orientation.y, grid.info.origin.orientation.z,
                             grid.info.origin.orientation.w)
            if any(not math.isfinite(value) for value in origin_values):
                raise ValueError('edited map origin must contain only finite values')
            if any(int(value) < -1 or int(value) > 100 for value in grid.data):
                raise ValueError('edited occupancy values must be in [-1, 100]')
            q = grid.info.origin.orientation
            q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if q_norm < 1e-6:
                raise ValueError('edited map origin quaternion is invalid')
            output = source / name
            output.mkdir(parents=False, exist_ok=False)
            occupancy = [int(value) for value in grid.data]
            mask = list(request.keepout_mask) if request.keepout_mask else [255] * count
            for index, value in enumerate(mask):
                if int(value) <= 20:
                    occupancy[index] = 100
            pixels = pgm_from_occupancy(width, height, occupancy)
            (output / 'map.pgm').write_bytes(encode_pgm(width, height, 255, pixels))
            q = grid.info.origin.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            yaml_data = {
                'image': 'map.pgm',
                'resolution': float(grid.info.resolution),
                'origin': [float(grid.info.origin.position.x), float(grid.info.origin.position.y), yaw],
                'negate': 0,
                'occupied_thresh': 0.65,
                'free_thresh': 0.196,
                'mode': 'trinary',
            }
            (output / 'map.yaml').write_text(yaml.safe_dump(yaml_data, sort_keys=False), encoding='utf-8')
            keepout_pixels = [0 if int(value) <= 20 else 255 for value in mask]
            (output / 'keepout.pgm').write_bytes(encode_pgm(width, height, 255, [
                keepout_pixels[(height - 1 - y) * width + x]
                for y in range(height) for x in range(width)
            ]))
            keepout_yaml = dict(yaml_data)
            keepout_yaml['image'] = 'keepout.pgm'
            (output / 'keepout.yaml').write_text(yaml.safe_dump(keepout_yaml, sort_keys=False), encoding='utf-8')
            graph_path = source / 'road_network.json'
            if graph_path.is_file():
                safe_graph_path = graph_path.resolve(strict=True)
                safe_graph_path.relative_to(source)
                shutil.copy2(safe_graph_path, output / 'road_network.json')
            response.success = True
            response.message = 'edited map saved as a new map bundle; source map was not overwritten'
            response.saved_relative_directory = str(output.relative_to(self.project_root))
        except Exception as exc:
            if output is not None and output.exists():
                shutil.rmtree(output, ignore_errors=True)
            response.success = False
            response.message = str(exc)
            response.saved_relative_directory = ''
        return response

    def _load_road_network(self, request, response):
        try:
            directory = self._resolve(request.relative_directory, must_exist=True)
            path = directory / 'road_network.json'
            if path.is_file():
                path.resolve(strict=True).relative_to(directory)
                graph = validate_road_graph(path.read_text(encoding='utf-8'))
                if graph['frame_id'] != self.map_frame:
                    raise ValueError(f'road network frame_id must be {self.map_frame}')
            else:
                graph = {'version': 1, 'frame_id': self.map_frame, 'nodes': [], 'edges': []}
            response.success = True
            response.message = 'ok'
            response.graph_json = json.dumps(graph, ensure_ascii=False)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.graph_json = ''
        return response

    def _save_road_network(self, request, response):
        try:
            directory = self._resolve(request.relative_directory, must_exist=True)
            if not directory.is_dir():
                raise ValueError('relative_directory must be a directory')
            graph = validate_road_graph(request.graph_json)
            if graph['frame_id'] != self.map_frame:
                raise ValueError(f'road network frame_id must be {self.map_frame}')
            path = directory / 'road_network.json'
            temporary = directory / ('.road_network.' + uuid.uuid4().hex + '.tmp')
            temporary.write_text(json.dumps(graph, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            os.replace(temporary, path)
            response.success = True
            response.message = f'road network saved to {path.name}'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_active_goal()
        node._stop_process()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
