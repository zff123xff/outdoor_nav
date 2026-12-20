#!/usr/bin/env python3
"""Set and verify PX4 global origin after MAVROS/FCU is ready."""
import math
import time

import rclpy
from geographic_msgs.msg import GeoPointStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool

ORIGIN_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AutoSetGpOrigin(Node):
    def __init__(self):
        super().__init__("auto_set_gp_origin")
        self.lat = self.declare_parameter("latitude", 0.0).value
        self.lon = self.declare_parameter("longitude", 0.0).value
        self.alt = self.declare_parameter("altitude", 0.0).value
        self.delay_s = self.declare_parameter("startup_delay_s", 0.0).value
        self.tolerance_deg = self.declare_parameter("verify_tolerance_deg", 1e-6).value
        self.altitude_tolerance_m = self.declare_parameter("verify_tolerance_alt_m", 1.0).value
        self.max_retries = self.declare_parameter("max_retries", 3).value
        self.verify_timeout_s = self.declare_parameter("verify_timeout_s", 5.0).value
        self.fcu_state_timeout_s = self.declare_parameter("fcu_state_timeout_s", 1.5).value
        self.mavros_ns = self.declare_parameter("mavros_ns", "mavros").value
        if (not all(math.isfinite(v) for v in (self.lat, self.lon, self.alt)) or
                abs(self.lat) > 90.0 or abs(self.lon) > 180.0):
            self.get_logger().error("Invalid GPS origin parameters")
            raise ValueError("Invalid GPS origin parameters")

        topics = [
            f"/{self.mavros_ns}/mavros/set_gp_origin",
            f"/{self.mavros_ns}/mavros/global_position/set_gp_origin"]
        feedback_topics = [
            f"/{self.mavros_ns}/mavros/gp_origin",
            f"/{self.mavros_ns}/mavros/global_position/gp_origin"]
        self.pubs = [self.create_publisher(GeoPointStamped, topic, 10) for topic in topics]
        self.subs = [self.create_subscription(
            GeoPointStamped, topic, self.on_gp_origin, qos_profile_sensor_data)
            for topic in feedback_topics]
        self.origin_ready_pub = self.create_publisher(
            Bool, "navigation/gps_origin_ready", ORIGIN_QOS)
        self.create_subscription(
            State, f"/{self.mavros_ns}/mavros/state",
            self.on_fcu_state, qos_profile_sensor_data)

        self.fcu_connected = False
        self.fcu_at = None
        self.verified = False
        self.retry_count = 0
        self.startup_deadline = time.monotonic() + self.delay_s
        self.last_wait_log = 0.0
        self.startup_timer = self.create_timer(0.2, self.on_startup_tick)
        self.origin_heartbeat_timer = self.create_timer(1.0, self.publish_origin_ready)
        self.fcu_watchdog_timer = self.create_timer(0.2, self.check_fcu)
        self.verify_timer = None
        self.publish_origin_ready()
        self.get_logger().info(
            f"Waiting for FCU before setting origin [{self.lat:.8f}, {self.lon:.8f}, {self.alt:.2f}]")

    def publish_origin_ready(self):
        self.origin_ready_pub.publish(Bool(data=self.verified))

    def on_fcu_state(self, msg):
        was_connected = self.fcu_connected
        self.fcu_connected = bool(msg.connected)
        self.fcu_at = time.monotonic()
        if was_connected and not self.fcu_connected:
            self.invalidate_origin("FCU disconnected")
            self.ensure_startup_timer()
        elif self.fcu_connected and not was_connected and not self.verified:
            self.startup_deadline = time.monotonic() + self.delay_s
            self.ensure_startup_timer()

    def invalidate_origin(self, reason):
        if self.verified:
            self.get_logger().warn(f"GPS origin no longer trusted: {reason}")
        self.verified = False
        self.retry_count = 0
        self.publish_origin_ready()
        if self.verify_timer is not None:
            self.verify_timer.cancel()
            self.verify_timer = None

    def ensure_startup_timer(self):
        if self.startup_timer is None:
            self.startup_deadline = time.monotonic() + self.delay_s
            self.startup_timer = self.create_timer(0.2, self.on_startup_tick)

    def check_fcu(self):
        now = time.monotonic()
        if self.fcu_at is None or now - self.fcu_at > self.fcu_state_timeout_s:
            if self.fcu_connected or self.verified:
                self.fcu_connected = False
                self.invalidate_origin("FCU state heartbeat stale")
                self.ensure_startup_timer()

    def on_startup_tick(self):
        if self.verified:
            if self.startup_timer is not None:
                self.startup_timer.cancel()
                self.startup_timer = None
            return
        if not self.fcu_connected or time.monotonic() < self.startup_deadline:
            now = time.monotonic()
            if now - self.last_wait_log > 5.0:
                self.get_logger().info("Waiting for FCU connection before GPS origin setup")
                self.last_wait_log = now
            return
        if self.startup_timer is not None:
            self.startup_timer.cancel()
            self.startup_timer = None
        self.publish_gp_origin()

    def publish_gp_origin(self):
        if self.verified or not self.fcu_connected:
            return
        if not any(pub.get_subscription_count() > 0 for pub in self.pubs):
            self.get_logger().warn("Waiting for MAVROS set_gp_origin subscriber")
            self.schedule_retry()
            return
        if self.retry_count >= self.max_retries:
            self.get_logger().error("GPS origin retries exhausted; navigation stays blocked")
            self.retry_count = 0
            self.schedule_retry(5.0)
            return
        self.retry_count += 1
        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.position.latitude = self.lat
        msg.position.longitude = self.lon
        msg.position.altitude = self.alt
        for pub in self.pubs:
            pub.publish(msg)
        self.get_logger().info(f"Published PX4 GPS origin (attempt {self.retry_count}/{self.max_retries})")
        self.schedule_retry(self.verify_timeout_s)

    def schedule_retry(self, delay=None):
        if self.verify_timer is not None:
            self.verify_timer.cancel()
        self.verify_timer = self.create_timer(
            self.verify_timeout_s if delay is None else delay, self.on_verify_timeout)

    def on_verify_timeout(self):
        if self.verify_timer is not None:
            self.verify_timer.cancel()
            self.verify_timer = None
        if not self.verified:
            self.publish_gp_origin()

    def on_gp_origin(self, msg):
        if self.verified:
            return
        lat, lon, alt = msg.position.latitude, msg.position.longitude, msg.position.altitude
        if not all(math.isfinite(v) for v in (lat, lon, alt)):
            return
        if (abs(lat - self.lat) <= self.tolerance_deg and
                abs(lon - self.lon) <= self.tolerance_deg and
                abs(alt - self.alt) <= self.altitude_tolerance_m):
            self.verified = True
            if self.verify_timer is not None:
                self.verify_timer.cancel()
                self.verify_timer = None
            if self.startup_timer is not None:
                self.startup_timer.cancel()
                self.startup_timer = None
            self.publish_origin_ready()
            self.get_logger().info("PX4 GPS origin verified")
        else:
            self.get_logger().warn("Received PX4 GPS origin does not match configured origin")


def main(args=None):
    rclpy.init(args=args)
    node = AutoSetGpOrigin()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
