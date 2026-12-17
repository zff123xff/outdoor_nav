#!/usr/bin/env python3
"""Latest-only low-bandwidth live lidar adapter, in a separate ROS process."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from cloud_utils import sample_xyz


def make_cloud(header, xyz):
    fields = [PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, k in enumerate(('x', 'y', 'z'))]
    return PointCloud2(header=header, height=1, width=len(xyz), fields=fields,
                       is_bigendian=False, point_step=12, row_step=12 * len(xyz),
                       data=xyz.tobytes(), is_dense=True)


class Telemetry(Node):
    def __init__(self):
        super().__init__('operator_telemetry')
        self.declare_parameter('cloud_topic', 'livox/lidar')
        self.declare_parameter('cloud_hz', 2.0)
        self.declare_parameter('max_points', 10000)
        hz = self.get_parameter('cloud_hz').value
        self.limit = self.get_parameter('max_points').value
        if not 0.2 <= hz <= 5.0 or not 100 <= self.limit <= 20000:
            raise ValueError('Telemetry limits out of range')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latest = None
        self.publisher = self.create_publisher(PointCloud2, 'operator/live_cloud', qos)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                 self.receive, qos)
        self.create_timer(1.0 / hz, self.tick)

    def receive(self, msg):
        self.latest = (time.monotonic(), msg)

    def tick(self):
        value, self.latest = self.latest, None
        if value is None or self.publisher.get_subscription_count() == 0:
            return
        received, msg = value
        if time.monotonic() - received > 1.0:
            return
        try:
            xyz = sample_xyz(msg, self.limit)
            self.publisher.publish(make_cloud(msg.header, xyz))
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning('Display cloud dropped: ' + str(exc), throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = Telemetry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
