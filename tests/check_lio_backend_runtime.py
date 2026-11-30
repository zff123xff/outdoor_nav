import os
import random
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


def pump(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


random.seed(11)
removed_obstacle = (4.2, 0.12, 0.12, 1.0)
new_structure = (6.15, 0.18, 0.18, 1.0)
temporary_obstacle = (3.15, 3.15, 0.15, 1.0)
points = []
while len(points) < 2500:
    candidate = (random.uniform(-7, 7), random.uniform(-7, 7), random.uniform(-1, 2), 1.0)
    if any(sum((candidate[k] - special[k]) ** 2 for k in range(3)) < 0.8 ** 2
           for special in (removed_obstacle, new_structure, temporary_obstacle)):
        continue
    points.append(candidate)


def read_binary_pcd(path):
    data = path.read_bytes()
    marker = b'DATA binary\n'
    offset = data.index(marker) + len(marker)
    header = data[:offset].decode()
    assert 'FIELDS x y z intensity' in header, header
    assert (len(data) - offset) % 16 == 0
    return list(struct.iter_unpack('<ffff', data[offset:]))


def near(cloud, point, radius=0.3):
    return any(sum((p[k] - point[k]) ** 2 for k in range(3)) < radius ** 2 for p in cloud)
fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z', 'intensity'))]

with tempfile.TemporaryDirectory() as tmp:
    old = Path(tmp) / 'old_map.pcd'
    with old.open('w') as f:
        f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2501\nHEIGHT 1\n'
                'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2501\nDATA ascii\n')
        for p in points + [removed_obstacle]:
            f.write('%f %f %f %f\n' % p)
    cmd = [os.environ['LIO_BACKEND_BINARY'], '--ros-args', '-p', 'mode:=mapping',
           '-p', 'map_path:=' + str(old), '-p', 'output_dir:=' + tmp,
           '-p', 'require_grid_export:=true',
           '-p', 'keyframe_distance:=0.25', '-p', 'max_fitness:=5.0',
           '-p', 'static_min_hit_frames:=3', '-p', 'old_clear_min_free_frames:=5']
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        rclpy.init()
        node = rclpy.create_node('lio_backend_probe')
        odom_pub = node.create_publisher(Odometry, '/Odometry', 10)
        cloud_pub = node.create_publisher(PointCloud2, '/cloud_registered_body', 10)
        initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        grid_pub = node.create_publisher(OccupancyGrid, '/slam/occupancy_grid',
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL))
        received = []
        node.create_subscription(Odometry, '/localized_odom', lambda m: received.append(m), 10)
        save = node.create_client(Trigger, '/optimize_and_save_map')
        if not save.wait_for_service(timeout_sec=10):
            raise AssertionError('backend service unavailable')
        end = time.monotonic() + 10
        while (odom_pub.get_subscription_count() == 0 or
               cloud_pub.get_subscription_count() == 0 or
               initial_pub.get_subscription_count() == 0) and time.monotonic() < end:
            pump(node, 0.1)
        assert min(odom_pub.get_subscription_count(), cloud_pub.get_subscription_count(),
                   initial_pub.get_subscription_count()) > 0, 'backend subscriptions unavailable'
        first = Odometry()
        first.header.frame_id = 'camera_init'
        first.header.stamp = node.get_clock().now().to_msg()
        first.child_frame_id = 'body'
        first.pose.pose.orientation.w = 1.0
        for _ in range(3):
            odom_pub.publish(first)
            pump(node, 0.15)
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = node.get_clock().now().to_msg()
        initial.pose.pose.orientation.w = 1.0
        for _ in range(4):
            initial_pub.publish(initial)
            pump(node, 0.1)
        for i in range(7):
            position = i * 0.35
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.frame_id = 'camera_init'
            odom.header.stamp = stamp
            odom.child_frame_id = 'body'
            odom.pose.pose.position.x = position
            odom.pose.pose.orientation.w = 1.0
            header = Header()
            header.stamp = stamp
            header.frame_id = 'body'
            observed = points + [new_structure]
            if i == 0:
                observed.append(temporary_obstacle)
            cloud = point_cloud2.create_cloud(header, fields,
                    [(x - position, y, z, intensity) for x, y, z, intensity in observed])
            odom_pub.publish(odom)
            cloud_pub.publish(cloud)
            pump(node, 2)
        assert len(received) >= 6, f'only {len(received)} localized poses'
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.5
        grid.info.width = 3
        grid.info.height = 2
        grid.info.origin.position.x = -2.0
        grid.info.origin.position.y = -1.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0, 100, -1, -1, 50, 100]
        grid_pub.publish(grid)
        pump(node, 0.5)
        future = save.call_async(Trigger.Request())
        end = time.monotonic() + 15
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert future.done(), 'save service timeout'
        response = future.result()
        assert response.success, response.message
        saved = list(Path(tmp).glob('map_*/optimized_map.pcd'))
        assert len(saved) == 1, saved
        assert saved[0].stat().st_size > 1000
        assert (saved[0].parent / 'map.pgm').read_bytes() == (
            b'P5\n3 2\n255\n' + bytes([205, 127, 0, 254, 0, 205]))
        grid_yaml = (saved[0].parent / 'map.yaml').read_text()
        assert 'image: map.pgm' in grid_yaml and 'resolution: 0.5' in grid_yaml
        assert 'origin: [-2, -1, 0.0]' in grid_yaml
        metadata = (saved[0].parent / 'metadata.txt').read_text()
        assert 'parent_map ' + str(old) in metadata, metadata
        static_points = read_binary_pcd(saved[0])
        assert not near(static_points, removed_obstacle), 'removed old obstacle remains in static PCD'
        assert near(static_points, new_structure), 'stable new structure missing from static PCD'
        assert not near(static_points, temporary_obstacle), 'temporary obstacle entered static PCD'
        assert 'removed_old_voxels ' in metadata and 'excluded_new_voxels ' in metadata
        counts = dict(line.split(' ', 1) for line in metadata.splitlines() if ' ' in line)
        assert 1 <= int(counts['removed_old_voxels']) <= 5, counts
        assert int(counts['added_new_voxels']) > 0, counts
        assert int(counts['excluded_new_voxels']) > 0, counts
        print('PASS:', response.message, 'localized=', len(received))
    finally:
        if 'node' in locals():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        proc.terminate()
        try:
            output, _ = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            output, _ = proc.communicate()
        if proc.returncode not in (-15, -2, 0) or os.environ.get('LIO_DEBUG'):
            print('BACKEND OUTPUT:', output[-3000:])
