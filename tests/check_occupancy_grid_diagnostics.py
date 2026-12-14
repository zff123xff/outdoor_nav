#!/usr/bin/env python3
"""Synthetic TF, ray-update, and height-filter diagnostic contract check."""

import json
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster


def pump(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)


def transform(parent, child, xyz):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
    msg.transform.rotation.w = 1.0
    return msg


binary = os.environ.get(
    'SLAM_OCCUPANCY_GRID_BINARY',
    'install/lio_backend/lib/lio_backend/slam_occupancy_grid_node')
proc = subprocess.Popen([
    binary, '--ros-args',
    '-p', 'diagnostics_enabled:=true',
    '-p', 'map_frame:=map', '-p', 'base_frame:=base_link',
    '-p', 'lidar_frame:=livox_frame',
    '-p', 'resolution:=0.1', '-p', 'width:=100', '-p', 'height:=100',
    '-p', 'origin_x:=-5.0', '-p', 'origin_y:=-5.0',
], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

try:
    rclpy.init()
    node = rclpy.create_node('occupancy_grid_diagnostics_probe')
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform([
        transform('map', 'odom', (0.0, 0.0, 0.0)),
        transform('odom', 'base_link', (0.0, 0.0, 0.0)),
        transform('base_link', 'livox_frame', (0.12, 0.0, 0.30)),
        transform('livox_frame', 'imu_link', (0.04, 0.0, 0.0)),
    ])

    clouds = node.create_publisher(
        PointCloud2, '/cloud_registered_body', qos_profile_sensor_data)
    grid_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grids = []
    diagnostics = []
    node.create_subscription(OccupancyGrid, '/slam/occupancy_grid', grids.append, grid_qos)
    node.create_subscription(
        String, '/slam/occupancy_grid_ray_diagnostics', diagnostics.append, 10)

    fields = [PointField(name=name, offset=4 * index,
                         datatype=PointField.FLOAT32, count=1)
              for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
    points = [
        (2.0, 0.0, 0.5, 1.0),   # accepted: map/base height is 0.8 m
        (3.0, 0.0, -0.3, 1.0),  # rejected below z_min
        (1.0, 0.0, 2.5, 1.0),   # rejected above z_max
    ]

    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and clouds.get_subscription_count() == 0:
        pump(node, 0.1)
    assert clouds.get_subscription_count() > 0, 'occupancy node did not subscribe to cloud'

    for _ in range(3):
        header = Header()
        header.stamp = node.get_clock().now().to_msg()
        header.frame_id = 'imu_link'
        clouds.publish(point_cloud2.create_cloud(header, fields, points))
        pump(node, 0.25)
        if diagnostics:
            break

    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and (not diagnostics or not grids):
        pump(node, 0.1)
    assert diagnostics, 'no per-cloud ray diagnostic was published'
    assert grids, 'no occupancy grid was published'
    stats = json.loads(diagnostics[-1].data)

    assert stats['cloud_frame'] == 'imu_link', stats
    assert stats['processing_result'] == 'processed', stats
    assert stats['endpoint_source'].startswith('PointCloud2 xyz transformed'), stats
    assert stats['tf_query_stamp_ns'] == stats['cloud_stamp_ns'], stats
    assert stats['sensor_origin_in_grid'] is True, stats
    assert stats['point_filter_applied'] is True, stats
    assert stats['ray_tracing_applied'] is True, stats
    assert stats['finite_points'] == 3, stats
    assert stats['below_height_points'] == 1, stats
    assert stats['above_height_points'] == 1, stats
    assert stats['height_accepted_points'] == 1, stats
    assert stats['points_with_rays_applied'] == 1, stats
    assert stats['grid_hit_cell_update_operations'] == 1, stats
    assert stats['grid_free_cell_update_operations'] > 0, stats
    assert stats['height_accepted_endpoint_min_map_xyz'] == [2.16, 0.0, 0.8], stats
    assert stats['height_accepted_endpoint_max_map_xyz'] == [2.16, 0.0, 0.8], stats

    cloud_tf = stats['tf_map_from_cloud']['translation_xyz']
    lidar_tf = stats['tf_map_from_lidar']['translation_xyz']
    assert max(abs(a - b) for a, b in zip(cloud_tf, (0.16, 0.0, 0.30))) < 1e-5, stats
    assert max(abs(a - b) for a, b in zip(lidar_tf, (0.12, 0.0, 0.30))) < 1e-5, stats
    assert max(abs(a - b) for a, b in zip(
        stats['sensor_origin_map_xyz'], (0.12, 0.0, 0.30))) < 1e-5, stats
    assert stats['tf_map_from_cloud']['source_frame'] == 'imu_link', stats
    assert stats['tf_map_from_lidar']['source_frame'] == 'livox_frame', stats
    assert stats['tf_map_from_odom']['source_frame'] == 'odom', stats

    grid = grids[-1]
    # Use the configured double resolution for index math: OccupancyGrid stores
    # resolution as float32, so 5 m / 0.1f can round just below cell 50.
    hit_x = math.floor((2.16 - grid.info.origin.position.x) / 0.1)
    hit_y = math.floor((0.0 - grid.info.origin.position.y) / 0.1)
    assert grid.data[hit_y * grid.info.width + hit_x] == 100, (
        'accepted endpoint did not become an occupied grid cell')
    assert grid.data[hit_y * grid.info.width + hit_x - 1] == 0, (
        'the cell before the endpoint did not receive a free-space update')

    print('PASS:', json.dumps(stats, sort_keys=True))
    node.destroy_node()
    rclpy.shutdown()
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.communicate(timeout=3)
