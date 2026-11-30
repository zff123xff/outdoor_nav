"""Fail-closed navigation Twist gate; remote override remains on twist_mux."""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

from .core import VelocityGate, finite_twist
from .readiness import STATUS_QOS


class NavigationVelocityGate(Node):
    def __init__(self):
        super().__init__('navigation_velocity_gate')
        for name, default in (('command_timeout_s', .35), ('readiness_timeout_s', .5),
                              ('lease_timeout_s', .5), ('require_task_lease', True)):
            self.declare_parameter(name, default)
        self.policy = VelocityGate(*(
            self.get_parameter(name).value for name in
            ('command_timeout_s', 'readiness_timeout_s', 'lease_timeout_s', 'require_task_lease')))
        if min(self.policy.command_timeout_s, self.policy.readiness_timeout_s,
               self.policy.lease_timeout_s) <= 0:
            raise ValueError('gate timeouts must be positive')
        self.ready = self.active = False
        self.ready_at = self.lease_at = self.command_at = None
        self.command = Twist()
        self.publisher = self.create_publisher(Twist, 'cmd_vel_nav', 1)
        self.create_subscription(Twist, 'cmd_vel_nav_raw', self.on_command, 1)
        self.create_subscription(Bool, 'navigation/localization_ready', self.on_ready, STATUS_QOS)
        self.create_subscription(Bool, 'navigation/task_active', self.on_active, STATUS_QOS)
        self.create_timer(.05, self.tick)

    def on_ready(self, msg):
        self.ready = msg.data
        self.ready_at = time.monotonic()
        if not self.ready:
            self.command_at = None
            self.publisher.publish(Twist())

    def on_active(self, msg):
        self.active = msg.data
        self.lease_at = time.monotonic()
        if not self.active:
            self.command_at = None
            self.publisher.publish(Twist())

    def on_command(self, msg):
        if not finite_twist(msg):
            self.command_at = None
            self.publisher.publish(Twist())
            return
        self.command, self.command_at = msg, time.monotonic()

    def tick(self):
        now = time.monotonic()
        allowed = self.policy.allowed(now, self.command_at, self.ready_at,
                                      self.ready, self.lease_at, self.active)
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
