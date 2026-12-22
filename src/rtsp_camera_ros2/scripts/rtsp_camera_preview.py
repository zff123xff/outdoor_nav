#!/usr/bin/env python3
"""Demand-driven, latest-only JPEG preview; never used for navigation."""
from io import BytesIO
import time

from PIL import Image


def encode_rgb8(msg, max_width, max_height, quality):
    width, height, step = int(msg.width), int(msg.height), int(msg.step)
    if (msg.encoding.lower() != "rgb8" or width <= 0 or height <= 0
            or width * height > 16_777_216 or step < width * 3
            or len(msg.data) != step * height):
        raise ValueError("invalid RGB8 image dimensions, encoding or stride")
    image = Image.frombytes("RGB", (width, height), bytes(msg.data), "raw", "RGB", step, 1)
    image.thumbnail((max_width, max_height), getattr(Image, "Resampling", Image).BILINEAR)
    with BytesIO() as output:
        image.save(output, format="JPEG", quality=quality)
        return output.getvalue()


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image as RosImage, CompressedImage

    class Preview(Node):
        def __init__(self):
            super().__init__("rtsp_camera_preview")
            self.source = self.declare_parameter("image_topic", "front_camera/image_raw").value
            hz = self.declare_parameter("preview_hz", 5.0).value
            self.width = self.declare_parameter("max_width", 960).value
            self.height = self.declare_parameter("max_height", 540).value
            self.quality = self.declare_parameter("jpeg_quality", 70).value
            if not (0.5 <= hz <= 15.0 and 1 <= self.width <= 1920
                    and 1 <= self.height <= 1080 and 1 <= self.quality <= 95):
                raise ValueError("invalid camera preview limits")
            self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                  durability=DurabilityPolicy.VOLATILE)
            self.pub = self.create_publisher(
                CompressedImage, "front_camera/preview/compressed", self.qos)
            self.sub = None
            self.latest = None
            self.create_timer(1.0 / hz, self.tick)

        def receive(self, msg):
            self.latest = (msg, time.monotonic())

        def tick(self):
            if self.pub.get_subscription_count() == 0:
                if self.sub is not None:
                    self.destroy_subscription(self.sub)
                    self.sub = None
                self.latest = None
                return
            if self.sub is None:
                self.sub = self.create_subscription(RosImage, self.source, self.receive, self.qos)
                return
            sample, self.latest = self.latest, None
            if sample is None:
                return
            msg, received = sample
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            def fresh():
                age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
                return stamp_ns > 0 and -0.2 <= age <= 0.5 and time.monotonic() - received <= 0.5
            if not fresh():
                return
            try:
                encoded = encode_rgb8(msg, self.width, self.height, self.quality)
            except (ValueError, OSError) as error:
                self.get_logger().warning("Camera preview dropped: " + str(error),
                                          throttle_duration_sec=5.0)
                return
            if not fresh():
                return
            output = CompressedImage()
            output.header = msg.header
            output.format = "rgb8; jpeg compressed rgb8"
            output.data = encoded
            self.pub.publish(output)

    rclpy.init()
    node = None
    try:
        node = Preview()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
