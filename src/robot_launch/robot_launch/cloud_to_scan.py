"""Project a MID360 PointCloud2 to a planar LaserScan for 2D map localization."""
import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        self.declare_parameter('cloud_topic', 'livox/lidar')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('min_height', -0.35)
        self.declare_parameter('max_height', 0.45)
        self.declare_parameter('range_min', 0.2)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('beam_count', 720)
        self.declare_parameter('point_stride', 3)
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('scan_topic').value, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            PointCloud2, self.get_parameter('cloud_topic').value,
            self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, cloud):
        fields = {field.name: field for field in cloud.fields}
        if any(key not in fields or fields[key].datatype != PointField.FLOAT32
               for key in ('x', 'y', 'z')):
            return
        offsets = [fields[key].offset for key in ('x', 'y', 'z')]
        if max(offsets) + 4 > cloud.point_step:
            return
        beams = int(self.get_parameter('beam_count').value)
        if beams < 2:
            return
        scan = LaserScan()
        scan.header = cloud.header
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / (beams - 1)
        scan.range_min = float(self.get_parameter('range_min').value)
        scan.range_max = float(self.get_parameter('range_max').value)
        scan.ranges = [math.inf] * beams
        low = float(self.get_parameter('min_height').value)
        high = float(self.get_parameter('max_height').value)
        stride = max(1, int(self.get_parameter('point_stride').value))
        fmt = '>' if cloud.is_bigendian else '<'
        for row in range(cloud.height):
            base = row * cloud.row_step
            for col in range(0, cloud.width, stride):
                pos = base + col * cloud.point_step
                x, y, z = (struct.unpack_from(fmt + 'f', cloud.data, pos + offset)[0]
                           for offset in offsets)
                if not all(math.isfinite(v) for v in (x, y, z)) or not low <= z <= high:
                    continue
                distance = math.hypot(x, y)
                if not scan.range_min <= distance <= scan.range_max:
                    continue
                beam = min(beams - 1, max(0, int((math.atan2(y, x) + math.pi) /
                                                 scan.angle_increment)))
                scan.ranges[beam] = min(scan.ranges[beam], distance)
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
