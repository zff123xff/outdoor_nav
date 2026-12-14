#!/usr/bin/env python3
"""Runtime check of first-map anchoring on level and sloped starts."""
import math
import os
import random
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster


ROOT = Path(__file__).resolve().parents[1]


def rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mv(rotation, vector):
    return [sum(rotation[i][j] * vector[j] for j in range(3)) for i in range(3)]


def compose(a, b):
    rotated = mv(a[0], b[1])
    return mmul(a[0], b[0]), [a[1][i] + rotated[i] for i in range(3)]


def inverse(transform):
    rotation = [[transform[0][j][i] for j in range(3)] for i in range(3)]
    translated = mv(rotation, transform[1])
    return rotation, [-value for value in translated]


def quaternion(rotation):
    trace = sum(rotation[i][i] for i in range(3))
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return ((rotation[2][1] - rotation[1][2]) / scale,
                (rotation[0][2] - rotation[2][0]) / scale,
                (rotation[1][0] - rotation[0][1]) / scale, 0.25 * scale)
    index = max(range(3), key=lambda i: rotation[i][i])
    if index == 0:
        scale = math.sqrt(1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        return (0.25 * scale, (rotation[0][1] + rotation[1][0]) / scale,
                (rotation[0][2] + rotation[2][0]) / scale,
                (rotation[2][1] - rotation[1][2]) / scale)
    if index == 1:
        scale = math.sqrt(1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        return ((rotation[0][1] + rotation[1][0]) / scale, 0.25 * scale,
                (rotation[1][2] + rotation[2][1]) / scale,
                (rotation[0][2] - rotation[2][0]) / scale)
    scale = math.sqrt(1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
    return ((rotation[0][2] + rotation[2][0]) / scale,
            (rotation[1][2] + rotation[2][1]) / scale, 0.25 * scale,
            (rotation[1][0] - rotation[0][1]) / scale)


def tf_message(parent, child, transform):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = transform[1]
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = quaternion(transform[0])
    return msg


def set_odom_pose(msg, pose):
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = pose[1]
    (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
     msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = quaternion(pose[0])


def transform_from_msg(msg):
    q = msg.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = [
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ]
    t = msg.transform.translation
    return rotation, [t.x, t.y, t.z]


def run_case(probe, static_tf, binary, output_dir, ns, base_rpy, base_position,
             extra_args=(), surface_points=None, transient=(), concurrent=False):
    case_output_dir = Path(output_dir) / ns
    case_output_dir.mkdir(parents=True, exist_ok=True)
    process = subprocess.Popen([
        str(binary), '--ros-args', '-r', f'__ns:=/{ns}',
        '-p', 'mode:=mapping', '-p', f'output_dir:={case_output_dir}',
        '-p', 'map_frame:=' + ns + '/map', '-p', 'odom_frame:=' + ns + '/odom',
        '-p', 'base_frame:=' + ns + '/base_link', '-p', 'imu_frame:=' + ns + '/imu_link',
        '-p', 'lidar_frame:=' + ns + '/livox_frame',
        *extra_args,
    ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    corrections = []
    events = []
    if concurrent:
        from std_msgs.msg import String
        event_sub = probe.create_subscription(
            String, f'/{ns}/slam/backend_diagnostics', lambda m: events.append(m.data), 50)
    odom_pub = probe.create_publisher(Odometry, f'/{ns}/Odometry', 10)
    cloud_pub = probe.create_publisher(PointCloud2, f'/{ns}/cloud_registered_body', 10)
    grid_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid_pub = probe.create_publisher(OccupancyGrid, f'/{ns}/slam/occupancy_grid', grid_qos)
    sub = probe.create_subscription(TransformStamped, f'/{ns}/map_to_odom', corrections.append, 10)
    try:
        end = time.monotonic() + 8.0
        while (odom_pub.get_subscription_count() == 0 or cloud_pub.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
        assert odom_pub.get_subscription_count() and cloud_pub.get_subscription_count(), 'backend inputs unavailable'

        base_lidar = (rpy(0.02, 0.31, 0.24), [0.18, -0.03, 0.53])
        lidar_imu = (rpy(-0.01, 0.04, 0.16), [0.011, 0.023, -0.044])
        base_imu = compose(base_lidar, lidar_imu)
        static_tf.sendTransform([
            tf_message(ns + '/base_link', ns + '/livox_frame', base_lidar),
            tf_message(ns + '/livox_frame', ns + '/imu_link', lidar_imu),
        ])
        for _ in range(6):
            rclpy.spin_once(probe, timeout_sec=0.05)

        fields = [PointField(name=name, offset=index * 4,
                             datatype=PointField.FLOAT32, count=1)
                  for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
        odom_base_start = (rpy(*base_rpy), list(base_position))
        forward = [odom_base_start[0][0][0], odom_base_start[0][1][0],
                   odom_base_start[0][2][0]]
        expected_yaw = math.atan2(forward[1], forward[0])
        expected_map_rotation = rpy(0.0, 0.0, -expected_yaw)
        expected_map_translation = [-value for value in mv(expected_map_rotation, odom_base_start[1])]
        expected_map_odom = (expected_map_rotation, expected_map_translation)

        # The same horizontal surface is observed in map for each pose. This
        # exercises the actual first-keyframe pose, graph anchor and PCD save.
        surface = [(3.0 + 0.55 * ix, -3.0 + 0.55 * iy, -0.25, 1.0)
                   for ix in range(11) for iy in range(11)]
        surface = [point for point in surface if point[0] <= 8.5]
        if surface_points is not None:
            surface = surface_points
        map_base_rotation = mmul(expected_map_rotation, odom_base_start[0])
        save = probe.create_client(Trigger, f'/{ns}/optimize_and_save_map')
        for index in range(3):
            map_base = (map_base_rotation, [1.25 * index, 0.0, 0.0])
            odom_base = compose(inverse(expected_map_odom), map_base)
            odom_imu = compose(odom_base, base_imu)
            stamp = probe.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.frame_id = ns + '/odom'
            odom.header.stamp = stamp
            odom.child_frame_id = ns + '/imu_link'
            set_odom_pose(odom, odom_imu)
            cloud_header = Header()
            cloud_header.stamp = stamp
            cloud_header.frame_id = ns + '/imu_link'
            map_imu = compose(expected_map_odom, odom_imu)
            imu_map = inverse(map_imu)
            samples = surface + list(transient) if index == 0 else surface
            cloud_points = [mv(imu_map[0], point[:3]) for point in samples]
            cloud_points = [[cloud_points[i][axis] + imu_map[1][axis] for axis in range(3)] +
                            [samples[i][3]] for i in range(len(samples))]
            odom_pub.publish(odom)
            cloud_pub.publish(point_cloud2.create_cloud(cloud_header, fields, cloud_points))
            end = time.monotonic() + 3.0
            while len(corrections) <= index and time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.05)
            assert len(corrections) > index, f'{ns}: backend did not publish correction for scan {index}'
            received_map_odom = transform_from_msg(corrections[0])
            if index == 0:
                assert max(abs(received_map_odom[1][i] - expected_map_translation[i])
                           for i in range(3)) < 1e-5
                assert max(abs(received_map_odom[0][i][j] - expected_map_rotation[i][j])
                           for i in range(3) for j in range(3)) < 1e-5
                map_base_check = compose(received_map_odom, odom_base)
                assert max(abs(value) for value in map_base_check[1]) < 1e-5, (
                    'map origin is not first base_link origin')
                # Map z remains odom/gravity z on a slope; only heading is removed.
                assert max(abs(received_map_odom[0][i][2] - [0.0, 0.0, 1.0][i])
                           for i in range(3)) < 1e-5, (
                    'map -> odom incorrectly contains roll/pitch compensation')
                map_forward = mv(received_map_odom[0], forward)
                assert abs(map_forward[1]) < 1e-5 and map_forward[0] > 0.0
            time.sleep(0.1)

        assert save.wait_for_service(timeout_sec=5.0), f'{ns}: map save service unavailable'
        grid = OccupancyGrid()
        grid.header.frame_id = ns + '/map'
        grid.header.stamp = probe.get_clock().now().to_msg()
        grid.info.resolution = 0.5
        grid.info.width = 20
        grid.info.height = 20
        grid.info.origin.position.x = -5.0
        grid.info.origin.position.y = -5.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (grid.info.width * grid.info.height)
        grid_pub.publish(grid)
        rclpy.spin_once(probe, timeout_sec=0.2)
        future = save.call_async(Trigger.Request())
        end = time.monotonic() + 30.0
        if concurrent:
            while not any('optimize_and_save_begin' in e for e in events) and time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.01)
            assert not future.done() and time.monotonic() < end
            odom.header.stamp = cloud_header.stamp = probe.get_clock().now().to_msg()
            odom.pose.pose.position.x += 2.0
            odom_pub.publish(odom)
            cloud_pub.publish(point_cloud2.create_cloud(cloud_header, fields, cloud_points[:200]))
            while not any('"keyframe_count_after":4' in e for e in events) and not future.done() and time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.01)
            assert not future.done() and time.monotonic() < end, 'fourth keyframe blocked during save'
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.1)
        assert future.done(), f'{ns}: map save timed out'
        response = future.result()
        assert response.success, f'{ns}: map save failed: {response.message}'
        if concurrent:
            time.sleep(0.6)
        saved = list(case_output_dir.glob('map_*/optimized_map.pcd'))
        assert len(saved) == 1, f'{ns}: expected one saved PCD, got {saved}'
        metadata = (saved[0].parent / 'metadata.txt').read_text()
        for required in (
                'frame map', f'runtime_map_frame {ns}/map',
                'point_cloud_frame imu_link', f'runtime_imu_frame {ns}/imu_link',
                'keyframe_pose_frame imu_link',
                'map_convention gravity_aligned_base_origin_v1',
                'coordinate_datum base_link_at_mapping_start'):
            assert required in metadata, f'{ns}: missing {required!r} in metadata: {metadata}'
        assert 'keyframes 3' in metadata, f'{ns}: expected three anchored keyframes: {metadata}'
        # Saving must preserve map-coordinate raster origin; it must not apply
        # the new map->odom initialization a second time.
        if 'pcd_only:=true' in extra_args:
            assert not (saved[0].parent / 'map.yaml').exists()
            assert not (saved[0].parent / 'optimized_poses.txt').exists()
        else:
            grid_yaml = (saved[0].parent / 'map.yaml').read_text()
            assert 'resolution: 0.5' in grid_yaml and 'origin: [-5, -5, 0.0]' in grid_yaml, (
                f'{ns}: occupancy grid origin was changed: {grid_yaml}')
        saved_points = list(struct.iter_unpack('<ffff',
            saved[0].read_bytes()[saved[0].read_bytes().index(b'DATA binary\n') + len(b'DATA binary\n'):]))
        assert len(saved_points) >= 20, f'{ns}: too few confirmed static points: {len(saved_points)}'
        assert max(abs(point[2] + 0.25) for point in saved_points) < 0.02, (
            f'{ns}: saved horizontal surface was tilted or translated: z range '
            f'{min(p[2] for p in saved_points)}..{max(p[2] for p in saved_points)}')
        probe.destroy_client(save)
        return f'{ns}: origin, gravity alignment, graph anchor, metadata and horizontal PCD pass'
    finally:
        if concurrent:
            probe.destroy_subscription(event_sub)
        probe.destroy_subscription(sub)
        probe.destroy_publisher(grid_pub)
        probe.destroy_publisher(odom_pub)
        probe.destroy_publisher(cloud_pub)
        process.terminate()
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
        if concurrent:
            (case_output_dir / 'backend.log').write_text(output)
        if process.returncode not in (-15, -2, 0) or os.environ.get('MAP_ORIGIN_DEBUG'):
            print(output[-3000:])


def main():
    binary = Path(os.environ.get(
        'LIO_BACKEND_BINARY', ROOT / 'install/lio_backend/lib/lio_backend/lio_backend_node'))
    if not binary.is_file():
        raise RuntimeError(f'backend executable not found: {binary}')
    rclpy.init()
    probe = rclpy.create_node('new_map_origin_probe')
    static_tf = StaticTransformBroadcaster(probe)
    try:
        with tempfile.TemporaryDirectory(prefix='new_map_origin_') as output_dir:
            results = [
                run_case(probe, static_tf, binary, output_dir, 'map_origin_level',
                         (0.0, 0.0, 0.82), (2.1, -1.4, 0.35)),
                run_case(probe, static_tf, binary, output_dir, 'map_origin_slope',
                         (0.19, -0.24, 1.13), (-3.2, 4.4, 1.6)),
            ]
        print('PASS:', '; '.join(results))
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
