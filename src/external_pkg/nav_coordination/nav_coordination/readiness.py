"""Publish fresh localization readiness from real odom, cloud, TF and LIO state."""
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, PointCloud2
from mavros_msgs.msg import State
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener

from .core import Freshness, gps_fix_quality


STATUS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class LocalizationReadiness(Node):
    def __init__(self):
        super().__init__('localization_readiness')
        ns = self.get_namespace().strip('/')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('cloud_topic', 'livox/lidar')
        self.declare_parameter('localization_state_topic', 'localization_state')
        self.declare_parameter('healthy_localization_states', [1])
        self.declare_parameter('require_localization_state', True)
        self.declare_parameter('require_gps_health', False)
        self.declare_parameter('require_origin_ready', False)
        self.declare_parameter('gps_fix_topic', 'mavros/global_position/global')
        self.declare_parameter('fcu_state_topic', 'mavros/state')
        self.declare_parameter('gps_origin_ready_topic', 'navigation/gps_origin_ready')
        self.declare_parameter('gps_fix_timeout_s', 1.0)
        self.declare_parameter('gps_origin_timeout_s', 2.5)
        self.declare_parameter('fcu_state_timeout_s', 1.0)
        self.declare_parameter('gps_min_valid_duration_s', 3.0)
        self.declare_parameter('gps_max_horizontal_accuracy_m', 2.5)
        self.declare_parameter('require_gps_covariance', True)
        self.declare_parameter('odom_timeout_s', 1.0)
        self.declare_parameter('cloud_timeout_s', 3.0)
        self.declare_parameter('tf_timeout_s', 1.0)
        self.declare_parameter('localization_state_timeout_s', 1.0)
        self.declare_parameter('tf_max_age_s', 1.0)
        self.declare_parameter('map_frame', ns + '/map')
        self.declare_parameter('base_frame', ns + '/base_link')
        self.health = Freshness(
            self.get_parameter('odom_timeout_s').value,
            self.get_parameter('cloud_timeout_s').value,
            self.get_parameter('tf_timeout_s').value,
            self.get_parameter('require_localization_state').value)
        self.healthy_states = set(self.get_parameter('healthy_localization_states').value)
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.tf_max_age_s = self.get_parameter('tf_max_age_s').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.state_at = None
        self.state_timeout_s = self.get_parameter('localization_state_timeout_s').value
        self.require_gps_health = self.get_parameter('require_gps_health').value
        self.require_origin_ready = self.get_parameter('require_origin_ready').value
        self.gps_fix_timeout_s = self.get_parameter('gps_fix_timeout_s').value
        self.gps_origin_timeout_s = self.get_parameter('gps_origin_timeout_s').value
        self.fcu_state_timeout_s = self.get_parameter('fcu_state_timeout_s').value
        self.gps_min_valid_duration_s = self.get_parameter('gps_min_valid_duration_s').value
        self.gps_max_horizontal_accuracy_m = self.get_parameter('gps_max_horizontal_accuracy_m').value
        self.require_gps_covariance = self.get_parameter('require_gps_covariance').value
        self.gps_at = self.gps_valid_since = self.fcu_at = self.origin_at = None
        self.gps_fix_ok = False
        self.gps_reason = 'GPS_NOT_RECEIVED'
        self.fcu_connected = False
        self.origin_ready = not self.require_origin_ready
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                 self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Int32, self.get_parameter('localization_state_topic').value,
                                 self.on_state, qos_profile_sensor_data)
        if self.require_gps_health:
            self.create_subscription(NavSatFix, self.get_parameter('gps_fix_topic').value,
                                     self.on_gps_fix, qos_profile_sensor_data)
            self.create_subscription(State, self.get_parameter('fcu_state_topic').value,
                                     self.on_fcu_state, qos_profile_sensor_data)
        if self.require_origin_ready:
            self.create_subscription(Bool, self.get_parameter('gps_origin_ready_topic').value,
                                     self.on_origin_ready, STATUS_QOS)
        self.ready_pub = self.create_publisher(Bool, 'navigation/localization_ready', STATUS_QOS)
        self.status_pub = self.create_publisher(String, 'navigation/localization_status', STATUS_QOS)
        self.ready_pub.publish(Bool(data=False))
        self.create_timer(0.2, self.tick)

    def valid_stamp(self, stamp):
        stamp_ns = Time.from_msg(stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        return stamp_ns > 0 and math.isfinite(age) and -0.2 <= age <= self.tf_max_age_s

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if (self.valid_stamp(msg.header.stamp) and
                all(math.isfinite(v) for v in values) and
                sum(v*v for v in (q.x, q.y, q.z, q.w)) > 0.5):
            self.health.odom_at = time.monotonic()

    def on_cloud(self, msg):
        if msg.width * msg.height > 0 and self.valid_stamp(msg.header.stamp):
            self.health.cloud_at = time.monotonic()

    def on_state(self, msg):
        self.health.localization_ok = msg.data in self.healthy_states
        self.state_at = time.monotonic()

    def on_gps_fix(self, msg):
        now = time.monotonic()
        self.gps_at = now
        valid, reason = gps_fix_quality(
            msg.status.status, msg.latitude, msg.longitude, msg.altitude,
            msg.position_covariance_type, msg.position_covariance,
            NavSatFix.COVARIANCE_TYPE_UNKNOWN,
            self.gps_max_horizontal_accuracy_m, self.require_gps_covariance)
        valid = valid and self.valid_stamp(msg.header.stamp)
        self.gps_fix_ok = valid
        self.gps_reason = reason if reason != 'OK' else ('OK' if valid else 'GPS_STAMP_INVALID')
        if valid:
            if self.gps_valid_since is None:
                self.gps_valid_since = now
        else:
            self.gps_valid_since = None

    def on_fcu_state(self, msg):
        self.fcu_connected = bool(msg.connected)
        self.fcu_at = time.monotonic()
        if not self.fcu_connected:
            self.gps_fix_ok = False
            self.gps_valid_since = None
            self.gps_reason = 'FCU_DISCONNECTED'

    def on_origin_ready(self, msg):
        self.origin_ready = bool(msg.data)
        self.origin_at = time.monotonic()

    def tick(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            if self.valid_stamp(tf.header.stamp):
                self.health.tf_at = time.monotonic()
        except Exception:
            pass
        now = time.monotonic()
        if self.health.require_localization_state and (
                self.state_at is None or now - self.state_at > self.state_timeout_s):
            self.health.localization_ok = False
        ready, reasons = self.health.check(now)
        if self.require_gps_health:
            if self.gps_at is None or now - self.gps_at > self.gps_fix_timeout_s:
                self.gps_fix_ok = False
                self.gps_valid_since = None
                self.gps_reason = 'GPS_FIX_STALE'
                reasons.append('GPS_FIX_STALE')
            if not self.gps_fix_ok:
                reasons.append(self.gps_reason if self.gps_reason != 'OK' else 'GPS_FIX_UNUSABLE')
            if (self.gps_valid_since is None or
                    now - self.gps_valid_since < self.gps_min_valid_duration_s):
                reasons.append('GPS_FIX_NOT_STABLE')
            if self.fcu_at is None or now - self.fcu_at > self.fcu_state_timeout_s:
                self.gps_fix_ok = False
                self.gps_valid_since = None
                self.gps_reason = 'FCU_STATE_STALE'
                reasons.append('FCU_STATE_STALE')
            elif not self.fcu_connected:
                reasons.append('FCU_DISCONNECTED')
        if self.require_origin_ready:
            if not self.origin_ready:
                reasons.append('GPS_ORIGIN_NOT_READY')
            if self.origin_at is None or now - self.origin_at > self.gps_origin_timeout_s:
                reasons.append('GPS_ORIGIN_STATUS_STALE')
        ready = not reasons
        self.ready_pub.publish(Bool(data=ready))
        self.status_pub.publish(String(data=json.dumps({
            'ready': ready, 'reasons': reasons,
            'gps_fix_ok': self.gps_fix_ok, 'gps_reason': self.gps_reason,
            'fcu_connected': self.fcu_connected, 'origin_ready': self.origin_ready})))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationReadiness()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
