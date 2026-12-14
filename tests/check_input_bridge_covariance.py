#!/usr/bin/env python3
"""Exercise bridge covariance projection and IMU/GPS frame handling."""
import math
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped


ROOT = Path(__file__).resolve().parents[1]
NS = 'bridge_covariance_test'


def rotation_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, cy * sp * cr - sy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def quaternion(rotation):
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return ((rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale, 0.25 * scale)
    axis = int(np.argmax(np.diag(rotation)))
    if axis == 0:
        scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        return (0.25 * scale, (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[2, 1] - rotation[1, 2]) / scale)
    if axis == 1:
        scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        return ((rotation[0, 1] + rotation[1, 0]) / scale, 0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale)
    scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
    return ((rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[1, 2] + rotation[2, 1]) / scale, 0.25 * scale,
            (rotation[1, 0] - rotation[0, 1]) / scale)


def set_pose(pose, xyz, rotation):
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion(rotation)


def mount_tf(parent, child, rotation, translation, stamp):
    message = TransformStamped()
    message.header.stamp = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x, message.transform.translation.y, \
        message.transform.translation.z = translation
    (message.transform.rotation.x, message.transform.rotation.y,
     message.transform.rotation.z, message.transform.rotation.w) = quaternion(rotation)
    return message


def covariance_matrix(seed):
    rng = np.random.default_rng(seed)
    factor = rng.normal(size=(6, 6))
    return factor @ factor.T + 0.05 * np.eye(6)


def assert_psd(flat, label):
    covariance = np.asarray(flat, dtype=float).reshape((6, 6))
    assert np.all(np.isfinite(covariance)), f'{label}: nonfinite covariance'
    assert np.allclose(covariance, covariance.T, atol=1e-8), f'{label}: asymmetric covariance'
    minimum = float(np.linalg.eigvalsh(covariance).min())
    assert minimum >= -1e-7, f'{label}: covariance is not PSD; min eigenvalue={minimum}'
    assert np.max(np.abs(covariance[:3, 3:])) > 1e-6, f'{label}: lost pose/twist cross terms'


def wait_for(node, predicate, timeout, description):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        rclpy.spin_once(node, timeout_sec=0.05)
    raise AssertionError(f'timed out waiting for {description}')


def make_odom(node, child, pose_covariance, twist_covariance, position=(2.1, -0.7, 1.3)):
    message = Odometry()
    message.header.frame_id = f'{NS}/odom'
    message.header.stamp = node.get_clock().now().to_msg()
    message.child_frame_id = child
    set_pose(message.pose.pose, position, rotation_rpy(0.21, -0.16, 0.73))
    message.pose.covariance = np.asarray(pose_covariance, dtype=float).reshape(-1).tolist()
    message.twist.twist.linear.x = 1.1
    message.twist.twist.linear.y = -0.3
    message.twist.twist.angular.z = 0.25
    message.twist.covariance = np.asarray(twist_covariance, dtype=float).reshape(-1).tolist()
    return message


def main():
    binary = Path(os.environ.get(
        'INPUT_BRIDGE_BINARY', ROOT / 'install/nav2_input_bridge/lib/nav2_input_bridge/input_bridge_node'))
    if not binary.is_file():
        raise RuntimeError(f'input bridge executable not found: {binary}')
    process = subprocess.Popen([
        str(binary), '--ros-args', '-r', f'__ns:=/{NS}',
        '-p', 'local_odom_topic:=input_odom', '-p', 'local_odom_fallback_topic:=unused_fallback',
        '-p', 'publish_base_odometry:=true', '-p', 'odom_output_topic:=base_odom',
    ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node('input_bridge_covariance_probe')
        outputs = []
        input_pub = node.create_publisher(Odometry, f'/{NS}/input_odom', 10)
        node.create_subscription(Odometry, f'/{NS}/base_odom', outputs.append, 10)
        static_tf = StaticTransformBroadcaster(node)
        base_lidar = (rotation_rpy(0.08, -0.12, 0.17), [0.22, -0.06, 0.48])
        lidar_imu = (rotation_rpy(-0.04, 0.19, -0.11), [0.07, 0.03, -0.09])
        base_imu_rotation = base_lidar[0] @ lidar_imu[0]
        base_imu_translation = base_lidar[1] + base_lidar[0] @ lidar_imu[1]
        stamp = node.get_clock().now().to_msg()
        mounts = [
            mount_tf(f'{NS}/base_link', f'{NS}/livox_frame', *base_lidar, stamp),
            mount_tf(f'{NS}/livox_frame', f'{NS}/imu_link', *lidar_imu, stamp),
        ]
        for _ in range(10):
            static_tf.sendTransform(mounts)
            rclpy.spin_once(node, timeout_sec=0.05)
        wait_for(node, lambda: input_pub.get_subscription_count() > 0, 8.0,
                 'input bridge odometry subscription')

        pose_cov = covariance_matrix(27)
        twist_cov = covariance_matrix(43)
        message = make_odom(node, f'{NS}/imu_link', pose_cov, twist_cov)
        input_pub.publish(message)
        wait_for(node, lambda: len(outputs) >= 1, 5.0, 'transformed IMU odometry')
        output = outputs[-1]
        assert (output.header.frame_id, output.child_frame_id) == (f'{NS}/odom', f'{NS}/base_link')
        assert_psd(output.pose.covariance, 'lever-arm pose covariance')
        assert_psd(output.twist.covariance, 'lever-arm twist covariance')
        assert np.linalg.norm(base_imu_translation) > 0.1

        indefinite = pose_cov.copy()
        indefinite[0, 0] = -4.0
        input_pub.publish(make_odom(node, f'{NS}/imu_link', indefinite, twist_cov))
        wait_for(node, lambda: len(outputs) >= 2, 5.0, 'PSD projection of indefinite covariance')
        assert_psd(outputs[-1].pose.covariance, 'projected indefinite pose covariance')

        # GPS/MAVROS reports the robot base origin directly. The bridge must
        # keep the pose as-is and must not apply the LiDAR/IMU mount.
        gps_position = (4.0, -1.5, 0.8)
        input_pub.publish(make_odom(node, f'{NS}/base_link', np.zeros((6, 6)),
                                    np.zeros((6, 6)), gps_position))
        wait_for(node, lambda: len(outputs) >= 3, 5.0, 'GPS/base_link odometry pass-through')
        gps_output = outputs[-1]
        assert np.allclose((gps_output.pose.pose.position.x, gps_output.pose.pose.position.y,
                            gps_output.pose.pose.position.z), gps_position, atol=1e-9)
        assert np.allclose(np.diag(np.asarray(gps_output.pose.covariance).reshape(6, 6)),
                           np.full(6, 1e6), atol=1e-9), 'unknown GPS covariance became falsely certain'
        assert np.allclose(np.diag(np.asarray(gps_output.twist.covariance).reshape(6, 6)),
                           np.full(6, 1e6), atol=1e-9), 'unknown GPS twist covariance became falsely certain'
        print('PASS: bridge IMU lever-arm covariance is symmetric/PSD; indefinite inputs are projected; GPS base pose bypasses LiDAR mount')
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
        if process.returncode not in (-15, -2, 0) or os.environ.get('BRIDGE_COV_DEBUG'):
            print(output[-3000:])


if __name__ == '__main__':
    main()
