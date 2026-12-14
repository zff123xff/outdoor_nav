"""Isolated ROS probe for request boundaries and optional PCL iteration diagnostics."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster


def wait(predicate):
    deadline = time.monotonic() + 16
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert predicate(), (statuses, log.read_text()[-1200:])


def send(pub, message, status):
    start = len(statuses)
    pub.publish(message)
    wait(lambda: status in statuses[start:])


def pair(index, offset, status):
    odom.header.stamp.sec = index
    odom_pub.publish(odom)
    header = Header(frame_id='imu_link', stamp=odom.header.stamp)
    send(cloud_pub, create_cloud(header, fields, [(x + offset, y, z, i)
                                                  for x, y, z, i in points]), status)


assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID')
debug = bool(os.environ.get('LIO_CHECK_ITERATIONS'))
config = Path(__file__).resolve().parents[1] / 'src/external_pkg/slam/LIO/lio_backend/config/backend.yaml'
points = [(x * .21, y * .21, z * .21, 1.) for x in range(-6, 7)
          for y in range(-5, 6) for z in range(5)]
fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
          for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
with tempfile.TemporaryDirectory() as directory:
    log = Path(directory) / 'backend.log'
    pcd = Path(directory) / 'map.pcd'
    pcd.write_text('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                   f'COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n'
                   + ''.join('%f %f %f %f\n' % p for p in points))
    rclpy.init()
    node = rclpy.create_node('request_probe')
    statuses = []
    node.create_subscription(String, 'backend_status', lambda m: statuses.append(m.data), 10)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    odom_pub = node.create_publisher(Odometry, 'Odometry', 10)
    cloud_pub = node.create_publisher(PointCloud2, 'cloud_registered_body', 10)
    tf = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child in [('base_link', 'livox_frame'), ('livox_frame', 'imu_link')]:
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.rotation.w = 1.
        transforms.append(t)
    tf.sendTransform(transforms)
    args = [os.environ['LIO_BACKEND_BINARY'], '--ros-args', '--params-file', str(config),
            '-p', 'mode:=localization', '-p', f'map_path:={pcd}']
    if debug:
        args.extend(['--log-level', 'lio_backend:=debug'])
    with log.open('w') as out:
        proc = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT)
    try:
        wait(lambda: all(p.get_subscription_count() for p in (initial_pub, odom_pub, cloud_pub))
             and node.count_publishers('backend_status'))
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.pose.pose.orientation.w = 1.
        send(initial_pub, initial, 'waiting_odom')
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'imu_link'
        odom.pose.pose.orientation.w = 1.
        # DDS endpoint discovery can precede the transient-local TF callback.
        def mounts_received():
            if 'Using static TF mounts' in log.read_text():
                return True
            odom.header.stamp.sec = 1
            odom_pub.publish(odom)
            cloud_pub.publish(create_cloud(Header(frame_id='imu_link', stamp=odom.header.stamp),
                                           fields, points))
            return False

        wait(mounts_received)
        send(initial_pub, initial, 'initialpose_received')
        send(initial_pub, initial, 'initialpose_received')
        odom.header.stamp.sec = 2
        odom_pub.publish(odom)
        header = Header(frame_id='imu_link')
        header.stamp.sec = 3
        cloud_pub.publish(create_cloud(header, fields, points))
        wait(lambda: 'pending_odom=1 pending_cloud=1' in log.read_text())
        assert 'RELOCALIZATION_MATCH_' not in log.read_text()
        pair(4, 100, 'localization_rejected')
        pair(5, 100, 'localization_rejected')
        pair(6, 0, 'localized')
        pair(7, 0, 'localized')
        send(initial_pub, initial, 'initialpose_received')
        pair(8, 0, 'localized')
        wait(lambda: 'COMPLETED] request_id=4' in log.read_text())
    finally:
        proc.terminate()
        proc.wait(timeout=8)
        node.destroy_node()
        rclpy.shutdown()
    logs = log.read_text()
    assert re.findall(r'RELOCALIZATION_(FAILED|CANCELLED|COMPLETED)\] request_id=(\d+)', logs) == [
        ('FAILED', '1'), ('CANCELLED', '2'), ('COMPLETED', '3'), ('COMPLETED', '4')]
    assert 'request_id=4 attempts=1' in logs and 'align_calls=76' in logs
    assert 'attempts=3' in logs and 'align_calls=78' in logs
    assert 'map_to_odom_committed=true status=localized' in logs
    if debug:
        exits = re.findall(r'RELOCALIZATION_EXIT\].*? exit=(\w+)', logs)
        assert len(exits) == 154 and 'unknown' not in exits
        assert exits.count('zero_direction') >= 77
        assert 'iteration=1 objective=' in logs and 'gradient_norm=' in logs
        print({reason: exits.count(reason) for reason in set(exits)})
        print('\n'.join(line for line in logs.splitlines() if 'ITERATION]' in line and 'attempt_id=3' in line))
    print('\n'.join(line for line in logs.splitlines() if 'MATCH_' in line or 'COMPLETED]' in line))
