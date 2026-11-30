"""Publish fresh localization readiness from real odom, cloud, TF and LIO state."""
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener

from .core import Freshness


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
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                 self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Int32, self.get_parameter('localization_state_topic').value,
                                 self.on_state, qos_profile_sensor_data)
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
        self.ready_pub.publish(Bool(data=ready))
        self.status_pub.publish(String(data=json.dumps({'ready': ready, 'reasons': reasons})))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationReadiness()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
