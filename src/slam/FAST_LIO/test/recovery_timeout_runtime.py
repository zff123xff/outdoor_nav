#!/usr/bin/env python3
"""Synthetic ROS check of the bounded recovery timeout.

A fault is injected with a 300 ms IMU hole; afterwards IMU keeps streaming but
no LiDAR coverage ever returns. The node must report a bounded WAITING timeout
and end in the explicit BLOCKED state instead of waiting forever or silently
returning to NORMAL. No hardware is used.
"""
import json
import os
import signal
import struct
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[4]
LOG = Path('/tmp/recovery_timeout_runtime.log')

rclpy.init()
node = rclpy.create_node('recovery_timeout_synthetic_source')
prefix = '/recovery_timeout_test'
imu_pub = node.create_publisher(Imu, prefix + '/imu', 500)
cloud_pub = node.create_publisher(PointCloud2, prefix + '/lidar', qos_profile_sensor_data)
odometry = []
diagnostics = []
node.create_subscription(Odometry, prefix + '/odom', lambda m: odometry.append(m), 100)
node.create_subscription(String, prefix + '/diagnostics', lambda m: diagnostics.append(json.loads(m.data)), 100)

cmd = [str(WORKSPACE / 'build/fast_lio/fastlio_mapping'), '--ros-args',
       '--params-file', str(ROOT / 'config/mid360.yaml'),
       '-r', '__node:=recovery_timeout_mapping',
       '-r', 'Odometry:=' + prefix + '/odom',
       '-r', 'lio_frame_diagnostics:=' + prefix + '/diagnostics',
       '-p', 'common.lid_topic:=' + prefix + '/lidar',
       '-p', 'common.imu_topic:=' + prefix + '/imu',
       '-p', 'pcd_save.pcd_save_en:=false', '-p', 'publish.map_en:=false',
       '-p', 'publish.scan_publish_en:=false', '-p', 'diagnostics_enabled:=false',
       '-p', 'point_filter_num:=1', '-p', 'filter_size_surf:=0.15', '-p', 'filter_size_map:=0.15',
       '-p', 'mapping.extrinsic_est_en:=false',
       '-p', 'mapping.extrinsic_T:=[0.0,0.0,0.0]',
        '-p', 'initialization.base_imu_T:=[0.0,0.0,0.0]',
        '-p', 'initialization.base_imu_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]',
       '-p', 'mapping.extrinsic_R:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]',
       # Compressed but self-consistent bounds for a short test run.
       '-p', 'recovery.waiting_timeout_s:=0.4',
       '-p', 'recovery.no_progress_timeout_s:=0.6',
       '-p', 'recovery.overall_timeout_s:=4.0',
       '-p', 'recovery.max_timeout_retries:=0']


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(.01, max(0., end - time.monotonic())))


def stamp(ns):
    from builtin_interfaces.msg import Time
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


points = []
for axis in range(3):
    for i in range(21):
        for j in range(21):
            p = [0., 0., 0.]
            p[axis] = 3.
            p[(axis + 1) % 3] = -2. + .2 * i
            p[(axis + 2) % 3] = -2. + .2 * j
            points.append(p)


def scan(begin):
    cloud = PointCloud2()
    cloud.header.stamp = stamp(begin)
    cloud.header.frame_id = 'recovery_timeout/livox'
    cloud.height = 1
    cloud.width = len(points)
    cloud.point_step = 24
    cloud.row_step = cloud.width * cloud.point_step
    cloud.is_dense = True
    cloud.fields = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in
                    [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('reflectivity', 12, 2),
                     ('tag', 13, 2), ('line', 14, 2), ('timestamp', 16, 8)]]
    cloud.data = b''.join(
        struct.pack('<fffBBBx d', *p, 100, 0, 0,
                    float(begin + round(i * 100000000 / (len(points) - 1))))
        for i, p in enumerate(points))
    return cloud


try:
    with LOG.open('w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        spin(2.)
        assert proc.poll() is None, LOG.read_text()
        assert imu_pub.get_subscription_count() > 0 and cloud_pub.get_subscription_count() > 0, \
            'DDS discovery failed'
        epoch = 1700000000000000000
        imu_time = -5000000

        def stream_imu_until(target):
            global imu_time
            while imu_time < target:
                imu_time += 5000000
                m = Imu()
                m.header.stamp = stamp(epoch + imu_time)
                m.linear_acceleration.z = 9.81
                imu_pub.publish(m)

        # Normal operation first: the map must exist for a real recovery prior.
        for i in range(10):
            stream_imu_until(i * 100000000 + 105000000)
            cloud_pub.publish(scan(epoch + i * 100000000))
            spin(.11)
        baseline = len(odometry)
        assert baseline > 0, f'No odometry before the fault: {LOG.read_text()[-2000:]}'
        # Inject the fault by jumping 300 ms forward in sensor time, then send a
        # scan so the discontinuity is detected on a real measurement.
        stream_imu_until(11 * 100000000 + 105000000 - 300000000)
        imu_time = 11 * 100000000 + 105000000
        m = Imu()
        m.header.stamp = stamp(epoch + imu_time)
        m.linear_acceleration.z = 9.81
        imu_pub.publish(m)
        cloud_pub.publish(scan(epoch + 11 * 100000000))
        spin(.15)
        # IMU keeps streaming but LiDAR never returns: the waiting budget must expire.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            imu_time += 5000000
            m = Imu()
            m.header.stamp = stamp(epoch + imu_time)
            m.linear_acceleration.z = 9.81
            imu_pub.publish(m)
            spin(.01)
        spin(.3)
        text = LOG.read_text()
        assert '[IMU_RECOVERY][GAP]' in text, text[-4000:]
        assert '[IMU_RECOVERY][TIMEOUT]' in text and 'kind=WAITING_FOR_DATA_TIMEOUT' in text, text[-4000:]
        assert 'action=BLOCK' in text, text[-4000:]
        assert 'to=BLOCKED' in text, text[-4000:]
        assert 'Recovery committed' not in text, text[-4000:]
        stopped = len(odometry)
        spin(.3)
        assert len(odometry) == stopped, 'Odometry must stay stopped while BLOCKED'
        result = {'blocked': True, 'timeout_kind': 'WAITING_FOR_DATA_TIMEOUT',
                  'odometry_before_fault': baseline, 'odometry_total': len(odometry),
                  'domain': os.environ.get('ROS_DOMAIN_ID', 'default'), 'hardware': False}
        Path('/tmp/recovery_timeout_runtime_result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result))
finally:
    if 'proc' in globals() and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
