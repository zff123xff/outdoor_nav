#!/usr/bin/env python3
"""Runtime hard keepout mask publisher for Nav2 costmap filters.

The keepout mask is independent of the static occupancy map and live obstacle
layer. A complete OccupancyGrid mask is replaced atomically on each edit.
"""
import base64
import json
import math
import time
from pathlib import Path

import rclpy
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from outdoor_operator.srv import CancelTask, UpdateKeepoutMask
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

from map_store import read_grid, resolve_map_root


LATCHED = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RuntimeKeepoutManager(Node):
    def __init__(self):
        super().__init__("runtime_keepout_manager")
        self.declare_parameter("workspace", str(Path.home() / "ww/outdoor_nav_1111"))
        self.declare_parameter("map_root", "")
        self.declare_parameter("allow_map_write", False)
        self.workspace = Path(self.get_parameter("workspace").value).resolve(strict=True)
        self.root = resolve_map_root(self.workspace, self.get_parameter("map_root").value)
        self.allow_map_write = bool(self.get_parameter("allow_map_write").value)
        self.ns = self.get_namespace().strip("/")
        if not self.ns:
            raise RuntimeError("A robot namespace is required")
        self.frame = self.ns + "/map"
        self.active = False
        self.control_enabled = False
        self.status_received_at = 0.0
        self.active_directory = ""
        self.map_msg = None
        self.mask_msg = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.mask_pub = self.create_publisher(OccupancyGrid, "keepout_filter_mask", LATCHED)
        self.info_pub = self.create_publisher(CostmapFilterInfo, "keepout_filter_info", LATCHED)
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(String, "manager/status", self.on_status, LATCHED)
        self.create_service(UpdateKeepoutMask, "manager/update_keepout_mask", self.update_mask)
        self.cancel_client = self.create_client(CancelTask, "manager/cancel_task")
        self.publish_filter_info()
        self.get_logger().info(
            "Runtime keepout manager ready; mask and filter info use transient-local QoS")

    def publish_filter_info(self):
        info = CostmapFilterInfo()
        info.header.frame_id = self.frame
        info.header.stamp = self.get_clock().now().to_msg()
        info.type = 0  # Nav2 keepout filter
        info.filter_mask_topic = "/" + self.ns + "/keepout_filter_mask"
        info.base = 0.0
        info.multiplier = 1.0
        self.info_pub.publish(info)

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        self.control_enabled = bool(status.get("control_enabled"))
        self.status_received_at = time.monotonic()
        active = bool(status.get("mode_running")) and status.get("active_mode") == "network_nav"
        directory = str(status.get("map_directory") or "")
        changed = active and (not self.active or directory != self.active_directory)
        self.active = active
        self.active_directory = directory if active else ""
        if changed and self.map_msg is not None:
            self.publish_saved_mask()

    def on_map(self, msg):
        if msg.header.frame_id and msg.header.frame_id.lstrip("/") != self.frame:
            self.get_logger().warning(
                "Ignoring map with unexpected frame: " + msg.header.frame_id)
            return
        self.map_msg = msg
        if self.active:
            self.publish_saved_mask()

    def empty_mask(self):
        if self.map_msg is None:
            return None
        mask = OccupancyGrid()
        mask.header.frame_id = self.frame
        mask.header.stamp = self.get_clock().now().to_msg()
        mask.info = self.map_msg.info
        mask.data = [0] * (mask.info.width * mask.info.height)
        return mask

    def geometry_matches(self, candidate):
        reference = self.map_msg
        if reference is None:
            return False
        a, b = candidate.info, reference.info
        if (candidate.header.frame_id.lstrip("/") != self.frame or
                a.width != b.width or a.height != b.height or
                abs(a.resolution - b.resolution) > 1e-6):
            return False
        for x, y in ((a.origin.position.x, b.origin.position.x),
                     (a.origin.position.y, b.origin.position.y),
                     (a.origin.position.z, b.origin.position.z)):
            if not math.isfinite(x) or abs(x - y) > 1e-5:
                return False
        return abs(yaw_of(a.origin.orientation) - yaw_of(b.origin.orientation)) < 1e-5

    def publish_saved_mask(self):
        if self.map_msg is None:
            return
        mask = self.empty_mask()
        try:
            if self.active_directory:
                data = read_grid(self.root, self.active_directory)
                if (data["width"] == mask.info.width and
                        data["height"] == mask.info.height and
                        abs(data["resolution"] - mask.info.resolution) < 1e-6 and
                        abs(data["origin"][0] - mask.info.origin.position.x) < 1e-5 and
                        abs(data["origin"][1] - mask.info.origin.position.y) < 1e-5):
                    raw = base64.b64decode(data["mask"], validate=True)
                    width, height = data["width"], data["height"]
                    # read_grid stores PGM order (top row first); OccupancyGrid
                    # stores bottom row first.
                    mask.data = [
                        100 if raw[(height - 1 - y) * width + x] else 0
                        for y in range(height) for x in range(width)
                    ]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning("Could not load saved keepout mask: " + str(exc))
        self.mask_msg = mask
        self.mask_pub.publish(mask)
        self.publish_filter_info()

    def robot_inside(self, mask):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame, self.ns + "/base_link", Time())
        except Exception:
            return False
        x = transform.transform.translation.x
        y = transform.transform.translation.y
        info = mask.info
        if info.resolution <= 0:
            return False
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        yaw = yaw_of(info.origin.orientation)
        mx = (math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution
        my = (-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution
        # Conservatively check the Go2 footprint, not only its center cell.
        radius = math.ceil(0.45 / info.resolution)
        cx, cy = math.floor(mx), math.floor(my)
        for iy in range(cy - radius, cy + radius + 1):
            for ix in range(cx - radius, cx + radius + 1):
                if ix < 0 or iy < 0 or ix >= info.width or iy >= info.height:
                    continue
                wx, wy = (ix + 0.5) - mx, (iy + 0.5) - my
                if wx * wx + wy * wy <= radius * radius and mask.data[iy * info.width + ix] >= 100:
                    return True
        return False

    def request_cancel(self):
        if not self.cancel_client.service_is_ready():
            self.get_logger().error(
                "Robot is inside a newly applied keepout, but cancel_task service is unavailable")
            return
        future = self.cancel_client.call_async(CancelTask.Request())
        def completed(result):
            try:
                response = result.result()
                if response.success:
                    self.get_logger().warning(
                        "Navigation cancelled because the robot footprint intersects a keepout")
                else:
                    self.get_logger().error("Could not cancel navigation: " + response.message)
            except Exception as exc:
                self.get_logger().error("Cancel-task request failed: " + str(exc))
        future.add_done_callback(completed)

    def update_mask(self, request, response):
        try:
            if not self.allow_map_write:
                raise ValueError("Runtime keepout updates require allow_map_write:=true")
            if (not self.control_enabled or time.monotonic() - self.status_received_at > 1.0):
                raise ValueError("Robot control is disabled or manager status is stale")
            if not self.active:
                raise ValueError("Runtime keepout updates require active network_nav mode")
            candidate = request.mask
            if not self.geometry_matches(candidate):
                raise ValueError("Keepout mask frame or geometry differs from active map")
            count = candidate.info.width * candidate.info.height
            if len(candidate.data) != count:
                raise ValueError("Keepout mask data length does not match map geometry")
            values = list(candidate.data)
            if any(value not in (0, 100) for value in values):
                raise ValueError("Keepout mask cells must be 0 (free) or 100 (lethal)")
            candidate.header.frame_id = self.frame
            candidate.header.stamp = self.get_clock().now().to_msg()
            inside = self.robot_inside(candidate)
            self.mask_msg = candidate
            self.mask_pub.publish(candidate)
            self.publish_filter_info()
            if inside:
                self.request_cancel()
                response.message = (
                    "Keepout updated. Robot is inside the newly applied keepout; "
                    "navigation cancellation was requested.")
            else:
                response.message = "Runtime keepout mask updated."
            response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response


def main():
    rclpy.init()
    node = RuntimeKeepoutManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
