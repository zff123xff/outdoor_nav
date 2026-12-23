"""GPS collection ROS adapter: store LLA, render with navigation's ENU origin."""
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from multi_goal_to_gp_goal.coordinates import lla_to_enu
from gps_points_store import (REFERENCE_NAMES, configured_origin, origin_from_parameters,
                              load_points, edit_points, create_folder)


class GpsPoints:
    def __init__(self, manager):
        self.m = manager
        self.directory = None
        self.points = []
        self.marker_ids = {}
        self.next_marker_id = 1_500_000_000
        self.origin = None
        self.source = ''
        self.message = ''
        self.pending = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = manager.create_publisher(MarkerArray, 'operator/gps_points', qos)
        self.state_pub = manager.create_publisher(String, 'operator/gps_points_state', qos)
        # Refresh the actual origin if a runtime parameter changes; this timer
        # is not a navigation/coordinate validity time gate.
        self.timer = manager.create_timer(2., lambda: self.refresh_origin())
        self.publish()

    def state(self):
        return dict(directory=self.directory.relative_to(self.m.workspace).as_posix() if self.directory else '',
                    points=[dict(p, marker_id=self.marker_ids[p['id']]) for p in self.points],
                    reference=list(self.origin) if self.origin is not None else None,
                    reference_source=self.source, reference_message=self.message)

    def set_points(self, directory, points):
        if directory != self.directory:
            self.marker_ids.clear()
        self.directory, self.points = directory, points
        wanted = {p['id'] for p in points}
        self.marker_ids = {k: v for k, v in self.marker_ids.items() if k in wanted}
        for p in points:
            if p['id'] not in self.marker_ids:
                self.marker_ids[p['id']] = self.next_marker_id
                self.next_marker_id += 1

    def operate(self, directory, operation, point_id='', latitude=0., longitude=0., altitude=0., note='', folder_name=''):
        if operation == 'load':
            points = load_points(directory)
        elif operation == 'create_folder':
            directory = create_folder(directory, folder_name)
            points = []
        else:
            points, point_id = edit_points(directory, operation, point_id, latitude, longitude, altitude, note)
        self.set_points(directory, points)
        self.refresh_origin(force=True)
        self.publish()
        return point_id

    def active_gps(self):
        return self.m.running() and self.m.mode == 'gps_navigation'

    def set_reference(self, origin, source, message=''):
        if (origin, source, message) != (self.origin, self.source, self.message):
            self.origin, self.source, self.message = origin, source, message
            self.publish()

    def refresh_origin(self, force=False):
        if self.directory is None:
            return
        if self.active_gps():
            if not self.m.gps_param.service_is_ready():
                self.cancel_pending()
                self.set_reference(None, '', '等待运行中的 GPS 参考原点')
                return
            if self.source != 'active':
                self.set_reference(None, '', '正在读取运行中的 GPS 参考原点')
            if self.pending is not None:
                return
            try:
                self.pending = self.m.gps_param.call_async(
                    GetParameters.Request(names=[*REFERENCE_NAMES, 'goal_output_frame']))
                self.pending.add_done_callback(self.on_reference)
            except Exception as exc:
                self.pending = None
                self.set_reference(None, '', str(exc))
        else:
            self.cancel_pending()
            if self.m.running():
                self.set_reference(None, '', '当前为非 GPS 导航模式，暂不显示 GPS 点')
                return
            if not force and self.source == 'configured':
                return
            try:
                configured = self.m.get_parameter('params_file').value
                path = Path(configured) if configured else Path(get_package_share_directory('robot_launch')) / 'config/go2w_nav2.yaml'
                self.set_reference(configured_origin(path, self.m.ns), 'configured')
            except Exception as exc:
                self.set_reference(None, '', '无法读取 GPS 配置原点: ' + str(exc))

    def cancel_pending(self):
        if self.pending is not None:
            future, self.pending = self.pending, None
            future.cancel()

    def on_reference(self, future):
        if self.pending is not future:
            return
        self.pending = None
        if not self.active_gps():
            return
        try:
            self.set_reference(origin_from_parameters(future.result().values, self.m.frame), 'active')
        except Exception as exc:
            self.set_reference(None, '', str(exc))

    def publish(self):
        self.state_pub.publish(String(data=json.dumps(self.state(), ensure_ascii=False, allow_nan=False)))
        def marker(ns, marker_id, kind):
            m = Marker()
            m.header.frame_id = self.m.frame
            m.header.stamp = self.m.get_clock().now().to_msg()
            m.ns, m.id, m.type = ns, marker_id, kind
            m.pose.orientation.w = 1.
            m.frame_locked = True
            m.color.r, m.color.g, m.color.b, m.color.a = .15, .85, .4, 1.
            return m
        clear = marker('gps', 0, Marker.SPHERE)
        clear.action = Marker.DELETEALL
        markers = [clear]
        if self.origin is not None:
            for p in self.points:
                x,y,z = lla_to_enu(p['latitude'], p['longitude'], p['altitude'], *self.origin)
                marker_id = self.marker_ids[p['id']]
                dot = marker('gps_point', marker_id, Marker.SPHERE)
                dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = x,y,z
                dot.scale.x = dot.scale.y = dot.scale.z = .6
                markers.append(dot)
                label = marker('gps_note', marker_id, Marker.TEXT_VIEW_FACING)
                label.pose.position.x, label.pose.position.y, label.pose.position.z = x+.45,y+.45,z+.75
                label.scale.z = .5
                label.text = p['note'] or f"{p['latitude']:.7f}, {p['longitude']:.7f}"
                markers.append(label)
        self.marker_pub.publish(MarkerArray(markers=markers))
