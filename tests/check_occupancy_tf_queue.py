#!/usr/bin/env python3
"""Exercise exact-time occupancy TF queuing, ordering, expiry and overflow."""
import os
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


ROOT = Path(__file__).resolve().parents[1]
NS = 'occ_tf_queue_test'


def pump(node, duration=0.05):
    rclpy.spin_once(node, timeout_sec=duration)


def wait_for(node, predicate, timeout, description):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        pump(node, 0.02)
    raise AssertionError(f'timed out waiting for {description}')


def transform(parent, child, stamp_ns, xyz=(0.0, 0.0, 0.0)):
    msg = TransformStamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
    msg.transform.rotation.w = 1.0
    return msg


def cloud(stamp_ns):
    header = Header()
    header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    header.frame_id = f'{NS}/imu_link'
    fields = [PointField(name=name, offset=index * 4,
                         datatype=PointField.FLOAT32, count=1)
              for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
    points = [(1.0 + 0.03 * index, 0.02 * index, 0.5, 1.0) for index in range(40)]
    return point_cloud2.create_cloud(header, fields, points)


def main():
    binary = Path(os.environ.get(
        'SLAM_OCCUPANCY_GRID_BINARY',
        ROOT / 'install/lio_backend/lib/lio_backend/slam_occupancy_grid_node'))
    if not binary.is_file():
        raise RuntimeError(f'occupancy grid executable not found: {binary}')
    process = subprocess.Popen([
        str(binary), '--ros-args', '-r', f'__ns:=/{NS}',
        '-p', f'map_frame:={NS}/map', '-p', f'base_frame:={NS}/base_link',
        '-p', f'lidar_frame:={NS}/livox_frame', '-p', 'tf_queue_capacity:=5',
        '-p', 'tf_wait_timeout_ms:=750',
    ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node('occupancy_tf_queue_probe')
        grids, diagnostics = [], []
        node.create_subscription(
            __import__('nav_msgs.msg', fromlist=['OccupancyGrid']).OccupancyGrid,
            f'/{NS}/slam/occupancy_grid', grids.append, 10)
        node.create_subscription(String, f'/{NS}/slam/occupancy_grid_diagnostics',
                                 lambda msg: diagnostics.append(msg.data), 10)
        cloud_pub = node.create_publisher(PointCloud2, f'/{NS}/cloud_registered_body', 10)
        static_tf = StaticTransformBroadcaster(node)
        dynamic_tf = TransformBroadcaster(node)
        static_tf.sendTransform([
            transform(f'{NS}/base_link', f'{NS}/livox_frame', 0, (0.2, 0.0, 0.1)),
            transform(f'{NS}/livox_frame', f'{NS}/imu_link', 0, (0.1, 0.0, 0.0)),
        ])
        wait_for(node, lambda: cloud_pub.get_subscription_count() > 0, 8.0,
                 'occupancy cloud subscription')

        base = node.get_clock().now().nanoseconds
        t1, t2 = base - 20_000_000, base - 10_000_000
        # Samples arrive in reverse order before their dynamic TF. The queue
        # must hold both, process them by sample time after TF arrives late,
        # and never block the executor's TF subscription callbacks.
        cloud_pub.publish(cloud(t2))
        cloud_pub.publish(cloud(t1))
        pump(node, 0.1)
        dynamic_tf.sendTransform([
            transform(f'{NS}/map', f'{NS}/odom', t2),
            transform(f'{NS}/odom', f'{NS}/base_link', t2),
        ])
        dynamic_tf.sendTransform([
            transform(f'{NS}/map', f'{NS}/odom', t1),
            transform(f'{NS}/odom', f'{NS}/base_link', t1),
        ])
        try:
            wait_for(node, lambda: len(grids) >= 2, 3.0,
                     'late/out-of-order TF cloud processing')
        except AssertionError as error:
            raise AssertionError(f'{error}; diagnostics={diagnostics[-4:]}') from error

        # Simulate low-frequency backend matching: the correction value is
        # unchanged, but a new sample-time transform preserves TF coverage.
        t3 = base + 20_000_000
        dynamic_tf.sendTransform([
            transform(f'{NS}/map', f'{NS}/odom', t3),
            transform(f'{NS}/odom', f'{NS}/base_link', t3),
        ])
        cloud_pub.publish(cloud(t3))
        wait_for(node, lambda: len(grids) >= 3, 2.0, 'held correction at next cloud time')

        # A prior map -> odom sample must not be substituted at a newer cloud
        # time. The missing transform should expire and be counted as a drop.
        t4 = base + 80_000_000
        dynamic_tf.sendTransform(transform(f'{NS}/odom', f'{NS}/base_link', t4))
        cloud_pub.publish(cloud(t4))
        wait_for(node,
                 lambda: any('tf_timeout_drops=1' in item for item in diagnostics),
                 3.0, 'exact-time TF timeout diagnostics')
        assert len(grids) == 3, 'node substituted a latest map TF for a missing sample-time TF'

        # Fill the finite queue while map TF remains unavailable. Capacity five
        # must drop excess samples instead of retaining unbounded clouds.
        overflow_start = base + 200_000_000
        for index in range(8):
            cloud_pub.publish(cloud(overflow_start + index * 1_000_000))
        wait_for(node,
                 lambda: any('queue_overflow_drops=3' in item for item in diagnostics),
                 2.0, 'bounded queue overflow diagnostics')
        wait_for(node,
                 lambda: any('tf_timeout_drops=6' in item for item in diagnostics),
                 3.0, 'bounded queue timeout cleanup')
        assert any('tf_waits=' in item and 'queue_depth=' in item for item in diagnostics)
        print('PASS: delayed and out-of-order TF, held low-rate correction, exact-time timeout, bounded overflow')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        process.terminate()
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
        if process.returncode not in (-15, -2, 0) or os.environ.get('TF_QUEUE_DEBUG'):
            print(output[-3000:])


if __name__ == '__main__':
    main()
