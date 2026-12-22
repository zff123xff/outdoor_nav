#!/usr/bin/env python3
"""Keep a complete, visualization-only snapshot of the robot's static TFs.

The navigation tree stays untouched. Recreate the transient-local reader when
its publisher set changes, so a stopped GPS static map->odom is not replayed
after switching to a localization mode with a dynamic map->odom.
"""
import math


class StaticTfCache:
    def __init__(self, namespace):
        self.prefix = namespace.strip('/') + '/'
        self.publishers = None
        self.generation = 0
        self.transforms = {}

    def reconcile(self, publishers):
        publishers = frozenset(publishers)
        if publishers == self.publishers:
            return False
        self.publishers = publishers
        self.generation += 1
        self.transforms.clear()
        return True

    def receive(self, generation, transforms):
        if generation != self.generation:
            return
        for transform in transforms:
            child = transform.child_frame_id
            parent = transform.header.frame_id
            if child.startswith(self.prefix) and parent and parent != child:
                self.transforms[child] = transform

    def snapshot(self):
        return [self.transforms[child] for child in sorted(self.transforms)]


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from tf2_msgs.msg import TFMessage

    class StaticTfRelay(Node):
        def __init__(self):
            super().__init__('operator_static_tf_cache')
            self.declare_parameter('publish_hz', 2.0)
            hz = self.get_parameter('publish_hz').value
            if not math.isfinite(hz) or not 0.2 <= hz <= 5.0:
                raise ValueError('publish_hz must be in [0.2, 5.0]')
            self.cache = StaticTfCache(self.get_namespace())
            self.input_qos = QoSProfile(
                depth=100, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            output_qos = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.output = self.create_publisher(TFMessage, 'telemetry/tf_static', output_qos)
            self.reader = None
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(1.0 / hz, self.tick, clock=self.steady_clock)
            self.tick()

        def tick(self):
            # Endpoint GIDs, rather than node names, detect restarted publishers
            # even when the old and new launches use identical node names.
            publishers = {
                bytes(info.endpoint_gid)
                for info in self.get_publishers_info_by_topic('/tf_static')
            }
            if self.cache.reconcile(publishers):
                if self.reader is not None:
                    self.destroy_subscription(self.reader)
                generation = self.cache.generation
                self.reader = self.create_subscription(
                    TFMessage, '/tf_static',
                    lambda msg: self.cache.receive(generation, msg.transforms),
                    self.input_qos)
                # Replace the previous latched snapshot immediately; surviving
                # writers will refill the cache from their transient history.
                self.output.publish(TFMessage())
                self.get_logger().info(
                    f'Rebuilding static TF snapshot from {len(publishers)} publishers')
                return
            # One whole snapshot per sample, independent of panel subscriptions.
            # Preserve source timestamps; these are static, not dynamic poses.
            self.output.publish(TFMessage(transforms=self.cache.snapshot()))

    rclpy.init()
    node = StaticTfRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
