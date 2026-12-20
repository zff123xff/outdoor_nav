#!/usr/bin/env python3
"""Auto-set and verify MAVROS global_position/gp_origin."""

import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from geographic_msgs.msg import GeoPointStamped
from mavros_msgs.msg import State
from std_msgs.msg import Bool

ORIGIN_STATUS_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

class AutoSetGpOrigin(Node):
    def __init__(self):
        super().__init__("auto_set_gp_origin")

        self.lat = self.declare_parameter("latitude", 0.0).value
        self.lon = self.declare_parameter("longitude", 0.0).value
        self.alt = self.declare_parameter("altitude", 0.0).value
        self.delay_s = self.declare_parameter("startup_delay_s", 10.0).value
        self.tolerance_deg = self.declare_parameter("verify_tolerance_deg", 1e-6).value
        self.max_retries = self.declare_parameter("max_retries", 3).value
        self.verify_timeout_s = self.declare_parameter("verify_timeout_s", 5.0).value
        self.altitude_tolerance_m = self.declare_parameter("verify_tolerance_alt_m", 1.0).value
        # mavros_ns is the MAVROS node's namespace (e.g. "robot_a"). The MAVROS
        # node itself is named "mavros" under that namespace.
        #
        # IMPORTANT topic note: mavros's plugin allowlist loading loses the
        # per-plugin sub-namespace, so the global_position plugin's topics live
        # at "/{mavros_ns}/mavros/set_gp_origin" and "/{mavros_ns}/mavros/gp_origin"
        # (NO "global_position/" prefix — verified live on the domain).
        # In full-plugin-load mode they would be at ".../global_position/...".
        # To be robust to both layouts we publish to BOTH set_gp_origin topics
        # and subscribe to BOTH gp_origin topics.
        self.mavros_ns = self.declare_parameter("mavros_ns", "mavros").value

        if (not all(math.isfinite(v) for v in (self.lat, self.lon, self.alt)) or
                abs(self.lat) > 90.0 or abs(self.lon) > 180.0):
            self.get_logger().error("Invalid latitude/longitude parameters")
            sys.exit(1)

        set_gp_origin_topics = [
            f"/{self.mavros_ns}/mavros/set_gp_origin",
            f"/{self.mavros_ns}/mavros/global_position/set_gp_origin",
        ]
        gp_origin_topics = [
            f"/{self.mavros_ns}/mavros/gp_origin",
            f"/{self.mavros_ns}/mavros/global_position/gp_origin",
        ]

        self.pubs = [
            self.create_publisher(GeoPointStamped, topic, 10)
            for topic in set_gp_origin_topics
        ]
        self.subs = [
            self.create_subscription(
                GeoPointStamped, topic, self.on_gp_origin, qos_profile_sensor_data
            )
            for topic in gp_origin_topics
        ]
        self.get_logger().info(
            f"Publishing set_gp_origin on: {set_gp_origin_topics}; "
            f"subscribing gp_origin on: {gp_origin_topics}"
        )

        self.verified = False
        self.retry_count = 0
        self.fcu_connected = False
        self.startup_deadline = time.monotonic() + self.delay_s
        self.last_wait_log = 0.0
        self.fcu_at = None
        self.fcu_state_timeout_s = self.declare_parameter('fcu_state_timeout_s', 1.5).value
        self.startup_timer = None
        self.verify_timer = None
        self.origin_ready_pub = self.create_publisher(
            Bool, "navigation/gps_origin_ready", ORIGIN_STATUS_QOS
        )
        self.create_subscription(
            State, f"/{self.mavros_ns}/mavros/state",
            self.on_fcu_state, qos_profile_sensor_data
        )
        self.origin_heartbeat_timer = self.create_timer(1.0, self.publish_origin_ready)
        self.fcu_watchdog_timer = self.create_timer(0.2, self.check_fcu_state)
        self.publish_origin_ready()

        self.get_logger().info(
            f"Will set gp_origin to lat={self.lat:.8f}, lon={self.lon:.8f}, alt={self.alt:.3f} "
            f"after {self.delay_s}s delay"
        )
        self.startup_timer = self.create_timer(0.2, self.on_startup_delay)

    def publish_origin_ready(self):
        self.origin_ready_pub.publish(Bool(data=self.verified))

    def on_fcu_state(self, msg):
        connected = bool(msg.connected)
        was_connected = self.fcu_connected
        self.fcu_connected = connected
        self.fcu_at = time.monotonic()
        if was_connected and not connected:
            self.verified = False
            self.retry_count = 0
            self.publish_origin_ready()
            if self.verify_timer is not None:
                self.verify_timer.cancel()
                self.verify_timer = None
            if self.startup_timer is None:
                self.startup_deadline = time.monotonic() + 1.0
                self.startup_timer = self.create_timer(0.2, self.on_startup_delay)
        elif connected and not was_connected and self.startup_timer is None and not self.verified:
            self.startup_deadline = time.monotonic() + 1.0
            self.startup_timer = self.create_timer(0.2, self.on_startup_delay)

    def check_fcu_state(self):
        now = time.monotonic()
        if self.fcu_at is None or now - self.fcu_at > self.fcu_state_timeout_s:
            if self.fcu_connected or self.verified:
                self.fcu_connected = False
                self.verified = False
                self.retry_count = 0
                self.publish_origin_ready()
                if self.verify_timer is not None:
                    self.verify_timer.cancel()
                    self.verify_timer = None
                if self.startup_timer is None:
                    self.startup_deadline = now + 1.0
                    self.startup_timer = self.create_timer(0.2, self.on_startup_delay)

    def on_startup_delay(self):
        if self.verified:
            if self.startup_timer is not None:
                self.startup_timer.cancel()
                self.startup_timer = None
            return
        if time.monotonic() < self.startup_deadline or not self.fcu_connected:
            now = time.monotonic()
            if now - self.last_wait_log > 5.0:
                self.get_logger().info("Waiting for FCU connection before setting GPS origin")
                self.last_wait_log = now
            return
        if self.startup_timer is not None:
            self.startup_timer.cancel()
            self.startup_timer = None
        self.publish_gp_origin()

    def publish_gp_origin(self):
        if self.verified:
            return
        if not self.fcu_connected:
            self.get_logger().warn("FCU disconnected; deferring GPS origin setup")
            if self.verify_timer is None:
                self.verify_timer = self.create_timer(1.0, self.on_verify_timeout)
            return
        if not any(pub.get_subscription_count() > 0 for pub in self.pubs):
            now = time.monotonic()
            if now - self.last_wait_log > 5.0:
                self.get_logger().info("Waiting for MAVROS set_gp_origin subscriber")
                self.last_wait_log = now
            if self.verify_timer is None:
                self.verify_timer = self.create_timer(1.0, self.on_verify_timeout)
            return
        self.retry_count += 1
        if self.retry_count > self.max_retries:
            self.get_logger().error(
                "gp_origin setup failed after max retries; GPS navigation remains not ready"
            )
            self.verify_timer = None
            return

        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.position.latitude = self.lat
        msg.position.longitude = self.lon
        msg.position.altitude = self.alt
        for pub in self.pubs:
            pub.publish(msg)
        self.get_logger().info(
            f"Published set_gp_origin [{self.lat:.8f}, {self.lon:.8f}, {self.alt:.3f}] (attempt {self.retry_count}/{self.max_retries})"
        )

        # Start verify timeout timer
        if self.verify_timer is not None:
            self.verify_timer.cancel()
        self.verify_timer = self.create_timer(self.verify_timeout_s, self.on_verify_timeout)

    def on_verify_timeout(self):
        if self.verified:
            return
        self.verify_timer.cancel()
        self.verify_timer = None
        self.get_logger().warn(f"Verify timeout on attempt {self.retry_count}, retrying...")
        self.publish_gp_origin()

    def on_gp_origin(self, msg: GeoPointStamped):
        if self.verified:
            return
        lat = msg.position.latitude
        lon = msg.position.longitude
        alt = msg.position.altitude
        
        if not all(math.isfinite(v) for v in (lat, lon, alt)):
            return
        if (
            abs(lat - self.lat) < self.tolerance_deg
            and abs(lon - self.lon) < self.tolerance_deg
            and abs(alt - self.alt) < self.altitude_tolerance_m
        ):
            self.verified = True
            if self.verify_timer is not None:
                self.verify_timer.cancel()
                self.verify_timer = None
            self.publish_origin_ready()
            if self.startup_timer is not None:
                self.startup_timer.cancel()
                self.startup_timer = None
            self.get_logger().info(
                f"gp_origin verified successfully! "
                f"Target: [{self.lat:.8f}, {self.lon:.8f}, {self.alt:.3f}] | "
                f"Received: [{lat:.8f}, {lon:.8f}, {alt:.3f}]"
            )

        else:
            self.get_logger().warn(
                f"gp_origin mismatch! "
                f"Target: [{self.lat:.8f}, {self.lon:.8f}, {self.alt:.3f}] | "
                f"Received: [{lat:.8f}, {lon:.8f}, {alt:.3f}]"
            )

def main(args=None):
    rclpy.init(args=args)
    node = AutoSetGpOrigin()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
