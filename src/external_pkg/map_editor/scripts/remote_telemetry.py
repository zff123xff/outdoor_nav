#!/usr/bin/env python3
"""Stream remote ROS map, pose and logs to the Qt SSH client as JSON lines."""

import argparse
import base64
import json
import math
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import Log
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener


def emit(value):
    try:
        sys.stdout.write(json.dumps(value, separators=(',', ':')) + '\n')
        sys.stdout.flush()
    except BrokenPipeError:
        # The SSH reader is gone; exit even when no ROS topics are active.
        os._exit(0)


class Telemetry(Node):
    def __init__(self, namespace):
        super().__init__('map_editor_ssh_telemetry', namespace=namespace)
        self.namespace_name = namespace.strip('/')
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'slam/occupancy_grid', self.map_callback, map_qos)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, map_qos)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.costmap_callback, map_qos)
        self.create_subscription(Odometry, 'slam/map_pose', self.pose_callback, qos_profile_sensor_data)
        self.create_subscription(Log, '/rosout', self.log_callback, QoSProfile(depth=100))
        self.backend_status = ''
        self.backend_status_topic = self.get_namespace().rstrip('/') + '/backend_status'
        self.initialpose_topic = self.get_namespace().rstrip('/') + '/initialpose'
        self.backend_status_sub = self.create_subscription(
            String, 'backend_status', self.backend_status_callback, map_qos)
        self.create_timer(1.0, self.backend_status_snapshot)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(0.2, self.tf_callback)
        self.create_timer(1.0, lambda: emit(dict(kind='heartbeat')))
        self.last_costmap_emit = 0.0

    def backend_status_callback(self, msg):
        if msg.data == self.backend_status:
            return
        self.backend_status = msg.data
        self.backend_status_snapshot(event=True)

    def backend_status_snapshot(self, event=False):
        publishers = self.count_publishers(self.backend_status_topic)
        initialpose_ready = self.count_subscribers(self.initialpose_topic) > 0
        amcl_ready = initialpose_ready and any(
            endpoint.node_name == 'amcl'
            for endpoint in self.get_subscriptions_info_by_topic(self.initialpose_topic))
        if publishers != 1:
            self.backend_status = ''
        emit(dict(kind='backend_status', status=self.backend_status,
                  publishers=publishers, initialpose_ready=initialpose_ready,
                  amcl_ready=amcl_ready, event=event))

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y),
                          1 - 2 * (q.y * q.y + q.z * q.z))

    def map_callback(self, msg):
        if not msg.info.width or not msg.info.height or len(msg.data) != msg.info.width * msg.info.height:
            return
        data = bytes(value & 0xff for value in msg.data)
        origin_yaw = self.yaw_from_quaternion(msg.info.origin.orientation)
        emit(dict(kind='map', width=msg.info.width, height=msg.info.height,
                  resolution=msg.info.resolution, origin_x=msg.info.origin.position.x,
                  origin_y=msg.info.origin.position.y, origin_yaw=origin_yaw,
                  frame=msg.header.frame_id,
                  data=base64.b64encode(data).decode('ascii')))

    def costmap_callback(self, msg):
        now = time.monotonic()
        if now - self.last_costmap_emit < 1.0:
            return
        if (not msg.info.width or not msg.info.height or
                len(msg.data) != msg.info.width * msg.info.height or len(msg.data) > 64_000_000):
            return
        self.last_costmap_emit = now
        data = bytes(value & 0xff for value in msg.data)
        emit(dict(kind='costmap', width=msg.info.width, height=msg.info.height,
                  resolution=msg.info.resolution, origin_x=msg.info.origin.position.x,
                  origin_y=msg.info.origin.position.y,
                  origin_yaw=self.yaw_from_quaternion(msg.info.origin.orientation),
                  frame=msg.header.frame_id,
                  data=base64.b64encode(data).decode('ascii')))

    def pose_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        emit(dict(kind='pose', x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
                  yaw=yaw, frame=msg.header.frame_id))

    def tf_callback(self):
        prefix = self.namespace_name + '/' if self.namespace_name else ''
        try:
            transform = self.buffer.lookup_transform(prefix + 'map', prefix + 'base_link', rclpy.time.Time())
        except TransformException:
            return
        yaw = self.yaw_from_quaternion(transform.transform.rotation)
        emit(dict(kind='pose', x=transform.transform.translation.x,
                  y=transform.transform.translation.y, yaw=yaw, frame=prefix + 'map'))
        emit(dict(kind='tf_pose', x=transform.transform.translation.x,
                  y=transform.transform.translation.y, yaw=yaw, frame=prefix + 'map'))

    def log_callback(self, msg):
        if msg.msg.startswith(('[pose_diag]', '[imu_input_gap]')):
            return
        emit(dict(kind='log', node=msg.name, level=msg.level, message=msg.msg))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--namespace', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Telemetry(args.namespace)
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
