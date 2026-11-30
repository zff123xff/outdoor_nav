"""Exclusive task lease for future indoor and road executors."""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from task_interfaces.srv import AcquireTask, ReleaseTask, RenewTask

from .core import TaskLease
from .readiness import STATUS_QOS


class TaskCoordinator(Node):
    def __init__(self):
        super().__init__('task_coordinator_v2')
        self.declare_parameter('nav_mode', '')
        self.declare_parameter('lease_timeout_s', 2.0)
        self.declare_parameter('readiness_timeout_s', .5)
        self.lease = TaskLease(self.get_parameter('nav_mode').value,
                               self.get_parameter('lease_timeout_s').value)
        self.ready = False
        self.ready_at = None
        self.readiness_timeout_s = self.get_parameter('readiness_timeout_s').value
        self.create_subscription(Bool, 'navigation/localization_ready', self.on_ready, STATUS_QOS)
        self.active_pub = self.create_publisher(Bool, 'navigation/task_active', STATUS_QOS)
        self.status_pub = self.create_publisher(String, 'navigation/task_ownership', STATUS_QOS)
        self.create_service(AcquireTask, 'navigation/acquire_task', self.acquire)
        self.create_service(RenewTask, 'navigation/renew_task', self.renew)
        self.create_service(ReleaseTask, 'navigation/release_task', self.release)
        self.publish()
        self.create_timer(0.1, self.tick)

    def publish(self):
        self.active_pub.publish(Bool(data=bool(self.lease.request_id)))
        self.status_pub.publish(String(data=json.dumps({
            'mode': self.lease.mode, 'request_id': self.lease.request_id or '',
            'active': bool(self.lease.request_id), 'localization_ready': self.ready})))

    def on_ready(self, msg):
        self.ready = msg.data
        self.ready_at = time.monotonic()
        if not self.ready and self.lease.revoke():
            self.get_logger().warning('Localization lost; task lease revoked')
        self.publish()

    def acquire(self, request, response):
        now = time.monotonic()
        fresh = self.ready and self.ready_at is not None and now - self.ready_at <= self.readiness_timeout_s
        response.accepted, response.reason = self.lease.acquire(
            request.request_id, request.kind, fresh, now)
        self.publish()
        return response

    def renew(self, request, response):
        response.renewed, response.reason = self.lease.renew(request.request_id, time.monotonic())
        self.publish()
        return response

    def release(self, request, response):
        response.released, response.reason = self.lease.release(request.request_id)
        self.publish()
        return response

    def tick(self):
        now = time.monotonic()
        if self.ready_at is None or now - self.ready_at > self.readiness_timeout_s:
            if self.ready or self.lease.request_id:
                self.get_logger().warning('Readiness stream stale; task lease revoked')
                self.ready = False
                self.lease.revoke()
                self.publish()
        if self.lease.expire(now):
            self.get_logger().warning('Task lease expired; navigation output disabled')
        # A live coordinator publishes at 10 Hz; gate treats stream loss as unsafe.
        self.publish()


def main(args=None):
    rclpy.init(args=args)
    node = TaskCoordinator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
