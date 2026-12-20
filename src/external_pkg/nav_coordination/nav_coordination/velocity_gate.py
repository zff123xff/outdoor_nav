"""Fail-closed stamped navigation gate; remote override remains on twist_mux."""
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from .core import VelocityGate, finite_twist, StampedCommandFreshness
from .readiness import STATUS_QOS


class NavigationVelocityGate(Node):
    def __init__(self):
        super().__init__('navigation_velocity_gate')
        for name, default in (('command_timeout_s', .35), ('readiness_timeout_s', .5),
                              ('lease_timeout_s', .5), ('require_task_lease', True),
                              ('require_explicit_rearm', False)):
            self.declare_parameter(name, default)
        self.policy = VelocityGate(*(
            self.get_parameter(name).value for name in
            ('command_timeout_s', 'readiness_timeout_s', 'lease_timeout_s', 'require_task_lease')))
        if min(self.policy.command_timeout_s, self.policy.readiness_timeout_s,
               self.policy.lease_timeout_s) <= 0:
            raise ValueError('gate timeouts must be positive')
        self.ready = self.active = False
        self.require_explicit_rearm = self.get_parameter('require_explicit_rearm').value
        self.armed = not self.require_explicit_rearm
        self.ready_at = self.lease_at = self.command_at = None
        self.command = Twist()
        self.source = StampedCommandFreshness(min(.30, self.policy.command_timeout_s))
        self.publisher = self.create_publisher(Twist, 'cmd_vel_nav', 1)
        self.create_subscription(TwistStamped, 'cmd_vel_nav_raw', self.on_command, 1)
        self.create_subscription(Bool, 'navigation/localization_ready', self.on_ready, STATUS_QOS)
        self.create_subscription(Bool, 'navigation/task_active', self.on_active, STATUS_QOS)
        self.rearm_service = self.create_service(SetBool, 'navigation/rearm', self.on_rearm)
        self.create_timer(.05, self.tick)

    def revoke(self):
        self.command_at = None
        self.source.revoke(self.get_clock().now().nanoseconds)
        self.publisher.publish(Twist())

    def on_ready(self, msg):
        self.ready = msg.data
        self.ready_at = time.monotonic()
        if not self.ready:
            if self.require_explicit_rearm:
                self.armed = False
            self.revoke()

    def on_active(self, msg):
        self.active = msg.data
        self.lease_at = time.monotonic()
        if not self.active:
            self.revoke()

    def on_rearm(self, request, response):
        if not request.data:
            self.armed = False
            self.revoke()
            response.success = True
            response.message = 'Navigation output disarmed'
            return response
        now = time.monotonic()
        ready_fresh = (self.ready and self.ready_at is not None and
                       now - self.ready_at <= self.policy.readiness_timeout_s)
        if not ready_fresh:
            response.success = False
            response.message = 'Cannot rearm: localization readiness is false or stale'
            return response
        self.source.revoke(self.get_clock().now().nanoseconds)
        self.command_at = None
        self.command = Twist()
        self.armed = True
        response.success = True
        response.message = 'Armed; waiting for a fresh controller command'
        return response

    def on_command(self, msg):
        command = msg.twist
        now = time.monotonic()
        ros_ns = self.get_clock().now().nanoseconds
        stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        if self.require_explicit_rearm and not self.armed:
            self.source.invalidate()
            self.command_at = None
            self.publisher.publish(Twist())
            return
        if not finite_twist(command):
            self.revoke()
            return
        # Zero always stops, even if its timestamp is old or invalid.
        if not any((command.linear.x, command.linear.y, command.linear.z,
                    command.angular.x, command.angular.y, command.angular.z)):
            self.revoke()
            return
        if not self.policy.allowed(now, now, self.ready_at, self.ready, self.lease_at, self.active):
            self.revoke()
            return
        if (not msg.header.frame_id or not 0 <= msg.header.stamp.nanosec < 1000000000 or
                not self.source.accept(stamp_ns, ros_ns, now)):
            # Do not move the stop barrier for each old nonzero packet.
            self.source.invalidate()
            self.command_at = None
            self.publisher.publish(Twist())
            return
        self.command, self.command_at = command, now

    def tick(self):
        now = time.monotonic()
        readiness_fresh = (self.ready and self.ready_at is not None and
                           now - self.ready_at <= self.policy.readiness_timeout_s)
        if not readiness_fresh and self.require_explicit_rearm and self.armed:
            self.armed = False
            self.revoke()
        allowed = ((not self.require_explicit_rearm or self.armed) and
                   self.source.fresh(self.get_clock().now().nanoseconds, now) and
                   self.policy.allowed(now, self.command_at, self.ready_at,
                                       self.ready, self.lease_at, self.active))
        if not allowed and self.command_at is not None:
            self.revoke()
            return
        self.publisher.publish(self.command if allowed else Twist())


def main(args=None):
    rclpy.init(args=args)
    node = NavigationVelocityGate()
    try:
        rclpy.spin(node)
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
