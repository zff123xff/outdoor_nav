#!/usr/bin/env python3
"""Monitor Nav2 startup, with an optional deadline for missing odometry/TF."""
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = Node('lifecycle_startup_watchdog')
    timeout = float(node.declare_parameter('startup_timeout', 180.0).value)
    if timeout < 0:
        raise ValueError('startup_timeout must be nonnegative (0 means unlimited)')
    client = node.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
    deadline = None if timeout == 0 else time.monotonic() + timeout
    success = False
    try:
        while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
            remaining = None if deadline is None else max(0., deadline-time.monotonic())
            if not client.wait_for_service(timeout_sec=min(.5, remaining) if remaining is not None else .5):
                continue
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=min(1.0, remaining) if remaining is not None else 1.0)
            if future.done() and not future.exception() and future.result().success:
                success = True
                node.get_logger().info('Navigation startup verified: manager active and lifecycle bonds established')
                break
            if not future.done():
                client.remove_pending_request(future)
            # Use wall time: simulation time may be paused or unavailable.
            rclpy.spin_once(node, timeout_sec=min(.2, max(0.,deadline-time.monotonic())) if deadline is not None else .2)
        if not success and rclpy.ok() and deadline is not None:
            node.get_logger().error('Navigation startup deadline exceeded; shutting down navigation instead of waiting indefinitely')
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
