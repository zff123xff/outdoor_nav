"""Rate-limited latest-sample telemetry for Foxglove; not in the velocity path."""
import math
import zlib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker


class TelemetryBridge(Node):
    def __init__(self):
        super().__init__('telemetry_bridge')
        self.declare_parameter('cloud_input', 'cloud_registered_body')
        self.declare_parameter('cloud_input_fallback', '/cloud_registered_body')
        self.declare_parameter('max_cloud_points', 15000)
        self.declare_parameter('max_static_map_points', 60000)
        self.declare_parameter('cloud_rate_hz', 2.0)
        self.declare_parameter('costmap_rate_hz', 2.0)
        self.declare_parameter('path_rate_hz', 5.0)
        self.declare_parameter('odom_rate_hz', 10.0)
        self.declare_parameter('static_map_period_sec', 15.0)
        self.max_cloud_points = max(100, int(self.get_parameter('max_cloud_points').value))
        self.max_static_map_points = max(1000, int(self.get_parameter('max_static_map_points').value))
        self.cloud_period = 1.0 / max(0.2, float(self.get_parameter('cloud_rate_hz').value))
        self.costmap_period = 1.0 / max(0.2, float(self.get_parameter('costmap_rate_hz').value))
        self.path_period = 1.0 / max(0.2, float(self.get_parameter('path_rate_hz').value))
        self.odom_period = 1.0 / max(1.0, float(self.get_parameter('odom_rate_hz').value))
        self.static_map_period = max(5.0, float(self.get_parameter('static_map_period_sec').value))
        output_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        static_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub = self.create_publisher(PointCloud2, 'telemetry/lidar', output_qos)
        self.static_cloud_pub = self.create_publisher(PointCloud2, 'telemetry/pcd_map', static_qos)
        self.static_map_pub = self.create_publisher(OccupancyGrid, 'telemetry/map', static_qos)
        self.odom_pub = self.create_publisher(Odometry, 'telemetry/odom', output_qos)
        self.local_costmap_pub = self.create_publisher(OccupancyGrid, 'telemetry/local_costmap', 1)
        self.global_costmap_pub = self.create_publisher(OccupancyGrid, 'telemetry/global_costmap', 1)
        self.local_path_pub = self.create_publisher(Path, 'telemetry/teb_local_plan', output_qos)
        self.global_path_pub = self.create_publisher(Path, 'telemetry/teb_global_plan', output_qos)
        self.candidate_path_pub = self.create_publisher(Path, 'telemetry/teb_candidate_plan', output_qos)
        self.marker_pub = self.create_publisher(Marker, 'telemetry/teb_markers', output_qos)
        self.latest_cloud = None
        self.latest_static_cloud = None
        self.latest_static_signature = None
        self.latest_map = None
        self.latest_odom = None
        self.latest_local_costmap = None
        self.latest_global_costmap = None
        self.latest_local_path = None
        self.latest_global_path = None
        self.latest_candidate_path = None
        self.latest_marker = None
        self.last_cloud = 0.0
        self.last_costmap = 0.0
        self.last_path = 0.0
        self.last_odom = 0.0
        self.last_static_cloud_publish = 0.0
        self.last_static_map_publish = 0.0
        self.published_static_signature = None
        cloud_input = str(self.get_parameter('cloud_input').value)
        self.create_subscription(PointCloud2, cloud_input, self._cloud_callback, qos_profile_sensor_data)
        cloud_fallback = str(self.get_parameter('cloud_input_fallback').value)
        if cloud_fallback and cloud_fallback != cloud_input:
            self.create_subscription(PointCloud2, cloud_fallback, self._cloud_callback, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'pcd_map', self._static_cloud_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self._odom_callback, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', lambda msg: setattr(self, 'latest_map', msg), map_qos)
        self.create_subscription(OccupancyGrid, 'local_costmap/costmap',
                                 lambda msg: setattr(self, 'latest_local_costmap', msg), map_qos)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 lambda msg: setattr(self, 'latest_global_costmap', msg), map_qos)
        self.create_subscription(Path, 'teb_local_plan', lambda msg: setattr(self, 'latest_local_path', msg), 1)
        self.create_subscription(Path, 'teb_global_plan', lambda msg: setattr(self, 'latest_global_path', msg), 1)
        self.create_subscription(Path, 'teb_candidate_plan', lambda msg: setattr(self, 'latest_candidate_path', msg), 1)
        self.create_subscription(Marker, 'teb_markers', lambda msg: setattr(self, 'latest_marker', msg), 1)
        self.create_timer(0.05, self._publish_latest)

    def _cloud_callback(self, msg: PointCloud2) -> None:
        if msg.point_step > 0 and msg.width > 0 and msg.height > 0:
            self.latest_cloud = msg

    def _static_cloud_callback(self, msg: PointCloud2) -> None:
        if msg.point_step <= 0 or msg.width <= 0 or msg.height <= 0:
            return
        stamp = msg.header.stamp
        signature = (stamp.sec, stamp.nanosec, msg.width, msg.height,
                     len(msg.data), zlib.adler32(msg.data))
        if signature != self.latest_static_signature:
            self.latest_static_cloud = msg
            self.latest_static_signature = signature

    def _odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg

    @staticmethod
    def _decimate_cloud(source: PointCloud2, max_points: int) -> PointCloud2 | None:
        total = int(source.width) * int(source.height)
        if total <= 0 or source.point_step <= 0 or len(source.data) < source.row_step * source.height:
            return None
        stride = max(1, math.ceil(total / max_points))
        packed = bytearray()
        for point_index in range(0, total, stride):
            row = point_index // source.width
            col = point_index % source.width
            start = row * source.row_step + col * source.point_step
            packed.extend(source.data[start:start + source.point_step])
        if not packed:
            return None
        result = PointCloud2()
        result.header = source.header
        result.height = 1
        result.width = len(packed) // source.point_step
        result.fields = source.fields
        result.is_bigendian = source.is_bigendian
        result.point_step = source.point_step
        result.row_step = len(packed)
        result.data = bytes(packed)
        result.is_dense = source.is_dense
        return result

    def _publish_latest(self) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        if self.latest_odom is not None and now - self.last_odom >= self.odom_period:
            self.odom_pub.publish(self.latest_odom)
            self.last_odom = now
        if self.latest_cloud is not None and now - self.last_cloud >= self.cloud_period:
            reduced = self._decimate_cloud(self.latest_cloud, self.max_cloud_points)
            if reduced is not None:
                self.cloud_pub.publish(reduced)
            self.last_cloud = now
        if self.latest_static_cloud is not None and (
                self.latest_static_signature != self.published_static_signature or
                now - self.last_static_cloud_publish >= self.static_map_period):
            reduced = self._decimate_cloud(self.latest_static_cloud, self.max_static_map_points)
            if reduced is not None:
                self.static_cloud_pub.publish(reduced)
                self.published_static_signature = self.latest_static_signature
                self.last_static_cloud_publish = now
        if self.latest_map is not None and now - self.last_static_map_publish >= self.static_map_period:
            self.static_map_pub.publish(self.latest_map)
            self.last_static_map_publish = now
        if now - self.last_costmap >= self.costmap_period:
            if self.latest_local_costmap is not None:
                self.local_costmap_pub.publish(self.latest_local_costmap)
            if self.latest_global_costmap is not None:
                self.global_costmap_pub.publish(self.latest_global_costmap)
            self.last_costmap = now
        if now - self.last_path >= self.path_period:
            if self.latest_local_path is not None:
                self.local_path_pub.publish(self.latest_local_path)
            if self.latest_global_path is not None:
                self.global_path_pub.publish(self.latest_global_path)
            if self.latest_candidate_path is not None:
                self.candidate_path_pub.publish(self.latest_candidate_path)
            if self.latest_marker is not None:
                self.marker_pub.publish(self.latest_marker)
            self.last_path = now


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
