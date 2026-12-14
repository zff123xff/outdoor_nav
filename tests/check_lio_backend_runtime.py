import os
import math
import json
import random
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def pump(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def selected_keyframe_count(messages):
    counts = []
    for message in messages:
        try:
            event = json.loads(message)
        except (TypeError, json.JSONDecodeError):
            continue
        if event.get('event') == 'keyframe_candidate' and event.get('selected'):
            counts.append(int(event.get('keyframe_count_after', 0)))
    return max(counts, default=0)


def send_initialpose_until_ready(node, publisher, message, statuses):
    end = time.monotonic() + 8
    while time.monotonic() < end and not any(
            status in ('initialpose_received', 'localized') for status in statuses):
        publisher.publish(message)
        pump(node, 0.2)
    assert any(status in ('initialpose_received', 'localized') for status in statuses), (
        f'backend did not accept initialpose; recent statuses={statuses[-8:]}')


def assert_map_to_odom_tf(node, buffer):
    end = time.monotonic() + 3
    while time.monotonic() < end and not buffer.can_transform('map', 'odom', Time()):
        pump(node, 0.1)
    assert buffer.can_transform('map', 'odom', Time()), 'adapter did not publish map -> odom TF'
    transform = buffer.lookup_transform('map', 'odom', Time())
    assert (transform.header.frame_id, transform.child_frame_id) == ('map', 'odom')
    publishers = {item.node_name for item in node.get_publishers_info_by_topic('/tf')}
    assert publishers == {'map_to_odom_tf_adapter'}, (
        f'unexpected dynamic TF publishers: {sorted(publishers)}')


random.seed(11)
removed_obstacle = (4.2, 0.12, 0.12, 1.0)
new_structure = (6.15, 0.18, 0.18, 1.0)
temporary_obstacle = (3.15, 3.15, 0.15, 1.0)
repeatedly_hit_old = (4.28, 2.18, 0.12, 1.0)
# Keep both x values away from voxel boundaries while making them occupy
# adjacent 0.3 m map voxels after PointCloud2 float32 conversion.
neighbor_protected_old = (4.24, 3.35, 0.12, 1.0)
neighbor_witness = (4.55, 3.35, 0.12, 1.0)
special_points = (removed_obstacle, new_structure, temporary_obstacle,
                  repeatedly_hit_old, neighbor_protected_old, neighbor_witness,
                  )
points = []
while len(points) < 2500:
    candidate = (random.uniform(-7, 7), random.uniform(-7, 7), random.uniform(-1, 2), 1.0)
    if any(sum((candidate[k] - special[k]) ** 2 for k in range(3)) < 0.8 ** 2
           for special in special_points):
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


def rotation_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def mat_vec(rotation, vector):
    return [sum(rotation[row][col] * vector[col] for col in range(3))
            for row in range(3)]


def mat_mul(left, right):
    return [[sum(left[row][k] * right[k][col] for k in range(3))
             for col in range(3)] for row in range(3)]


def compose(left, right):
    rotation = mat_mul(left[0], right[0])
    rotated = mat_vec(left[0], right[1])
    return rotation, [left[1][i] + rotated[i] for i in range(3)]


def inverse(transform):
    rotation = [[transform[0][col][row] for col in range(3)] for row in range(3)]
    translated = mat_vec(rotation, transform[1])
    return rotation, [-value for value in translated]


def apply(transform, point):
    rotated = mat_vec(transform[0], point)
    return [transform[1][i] + rotated[i] for i in range(3)]


def free_ray_endpoint(sensor_origin, target, scale=1.7):
    """Choose a return beyond the candidate voxel on the same ray."""
    return tuple(sensor_origin[i] + scale * (target[i] - sensor_origin[i])
                 for i in range(3)) + (1.0,)


def quaternion_from_rotation(rotation):
    trace = sum(rotation[i][i] for i in range(3))
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return ((rotation[2][1] - rotation[1][2]) / scale,
                (rotation[0][2] - rotation[2][0]) / scale,
                (rotation[1][0] - rotation[0][1]) / scale,
                0.25 * scale)
    axis = max(range(3), key=lambda i: rotation[i][i])
    if axis == 0:
        scale = math.sqrt(1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2]) * 2.0
        return (0.25 * scale, (rotation[0][1] + rotation[1][0]) / scale,
                (rotation[0][2] + rotation[2][0]) / scale,
                (rotation[2][1] - rotation[1][2]) / scale)
    if axis == 1:
        scale = math.sqrt(1.0 + rotation[1][1] - rotation[0][0] - rotation[2][2]) * 2.0
        return ((rotation[0][1] + rotation[1][0]) / scale, 0.25 * scale,
                (rotation[1][2] + rotation[2][1]) / scale,
                (rotation[0][2] - rotation[2][0]) / scale)
    scale = math.sqrt(1.0 + rotation[2][2] - rotation[0][0] - rotation[1][1]) * 2.0
    return ((rotation[0][2] + rotation[2][0]) / scale,
            (rotation[1][2] + rotation[2][1]) / scale, 0.25 * scale,
            (rotation[1][0] - rotation[0][1]) / scale)


def set_pose_from_transform(pose, transform):
    pose.position.x, pose.position.y, pose.position.z = transform[1]
    qx, qy, qz, qw = quaternion_from_rotation(transform[0])
    pose.orientation.x, pose.orientation.y = qx, qy
    pose.orientation.z, pose.orientation.w = qz, qw


def transform_message(parent, child, transform):
    message = TransformStamped()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x, message.transform.translation.y, \
        message.transform.translation.z = transform[1]
    (message.transform.rotation.x, message.transform.rotation.y,
     message.transform.rotation.z, message.transform.rotation.w) = \
        quaternion_from_rotation(transform[0])
    return message


def transform_tuple(message):
    t, q = message.transform.translation, message.transform.rotation
    rotation = [[1 - 2 * (q.y*q.y + q.z*q.z), 2 * (q.x*q.y - q.z*q.w),
                 2 * (q.x*q.z + q.y*q.w)],
                [2 * (q.x*q.y + q.z*q.w), 1 - 2 * (q.x*q.x + q.z*q.z),
                 2 * (q.y*q.z - q.x*q.w)],
                [2 * (q.x*q.z - q.y*q.w), 2 * (q.y*q.z + q.x*q.w),
                 1 - 2 * (q.x*q.x + q.y*q.y)]]
    return rotation, [t.x, t.y, t.z]


fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z', 'intensity'))]

with tempfile.TemporaryDirectory() as tmp:
    old = Path(tmp) / 'old_map.pcd'
    with old.open('w') as f:
        prior_points = points + [removed_obstacle, repeatedly_hit_old,
                                 neighbor_protected_old]
        f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\n'
                'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n' %
                (len(prior_points), len(prior_points)))
        for p in prior_points:
            f.write('%f %f %f %f\n' % p)
    cmd = [os.environ['LIO_BACKEND_BINARY'], '--ros-args', '--log-level',
           'lio_backend:=debug', '-p', 'mode:=mapping',
           '-p', 'map_path:=' + str(old), '-p', 'output_dir:=' + tmp,
           '-p', 'require_grid_export:=true',
           '-p', 'diagnostics_enabled:=true',
           '-p', 'keyframe_distance:=0.08', '-p', 'max_fitness:=5.0',
           '-p', 'initial_pose_search_xy:=0.02', '-p', 'initial_pose_search_yaw_deg:=0.5',
           '-p', 'static_min_hit_frames:=3', '-p', 'old_clear_min_free_frames:=5']
    if os.environ.get('LIO_CHECK_BRANCHES'):
        cmd.extend(['-p', 'registration_source_voxel_size:=0.4'])
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    adapter_proc = None
    try:
        rclpy.init()
        node = rclpy.create_node('lio_backend_probe')
        tf_buffer = Buffer(node=node)
        tf_listener = TransformListener(tf_buffer, node)
        odom_pub = node.create_publisher(Odometry, '/Odometry', 10)
        cloud_pub = node.create_publisher(PointCloud2, '/cloud_registered_body', 10)
        initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        grid_pub = node.create_publisher(OccupancyGrid, '/slam/occupancy_grid',
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL))
        corrections = []
        node.create_subscription(TransformStamped, '/map_to_odom',
                                 lambda m: corrections.append(m), 10)
        statuses = []
        backend_diagnostics = []
        status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            String, '/backend_status', lambda m: statuses.append(m.data), status_qos)
        node.create_subscription(
            String, '/slam/backend_diagnostics',
            lambda m: backend_diagnostics.append(m.data), 50)
        static_tf = StaticTransformBroadcaster(node)
        mapping_base_lidar = (rotation_from_rpy(0.0, 0.0, 0.0), [0.15, 0.0, 0.0])
        mapping_lidar_imu = (rotation_from_rpy(0.0, 0.0, 0.0), [0.05, 0.0, 0.0])
        mapping_base_imu = compose(mapping_base_lidar, mapping_lidar_imu)
        static_tf.sendTransform([
            transform_message('base_link', 'livox_frame', mapping_base_lidar),
            transform_message('livox_frame', 'imu_link', mapping_lidar_imu),
        ])
        adapter_executable = (Path(__file__).resolve().parents[1] /
                              'install/robot_launch/lib/robot_launch/map_to_odom_tf_adapter')
        adapter_proc = subprocess.Popen(
            [str(adapter_executable), '--ros-args',
             '-p', 'map_frame:=map', '-p', 'odom_frame:=odom',
             '-p', 'correction_topic:=map_to_odom'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        save = node.create_client(Trigger, '/optimize_and_save_map')
        if not save.wait_for_service(timeout_sec=10):
            raise AssertionError('backend service unavailable')
        end = time.monotonic() + 5
        while time.monotonic() < end and not any(
                item.node_name == 'map_to_odom_tf_adapter'
                for item in node.get_subscriptions_info_by_topic('/map_to_odom')):
            pump(node, 0.1)
        assert (
            any(item.node_name == 'map_to_odom_tf_adapter'
                for item in node.get_subscriptions_info_by_topic('/map_to_odom'))
        ), 'map_to_odom_tf_adapter did not subscribe to backend corrections'
        end = time.monotonic() + 10
        while (odom_pub.get_subscription_count() == 0 or
               cloud_pub.get_subscription_count() == 0 or
               initial_pub.get_subscription_count() == 0) and time.monotonic() < end:
            pump(node, 0.1)
        assert min(odom_pub.get_subscription_count(), cloud_pub.get_subscription_count(),
                   initial_pub.get_subscription_count()) > 0, 'backend subscriptions unavailable'
        first = Odometry()
        first.header.frame_id = 'odom'
        first.header.stamp = node.get_clock().now().to_msg()
        first.child_frame_id = 'imu_link'
        set_pose_from_transform(first.pose.pose, mapping_base_imu)
        for _ in range(3):
            odom_pub.publish(first)
            pump(node, 0.15)
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = node.get_clock().now().to_msg()
        initial.pose.pose.orientation.w = 1.0
        send_initialpose_until_ready(node, initial_pub, initial, statuses)
        for i in range(9):
            position = i * 0.12
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.header.stamp = stamp
            odom.child_frame_id = 'imu_link'
            odom_base = (rotation_from_rpy(0.0, 0.0, 0.0), [position, 0.0, 0.0])
            odom_imu = compose(odom_base, mapping_base_imu)
            set_pose_from_transform(odom.pose.pose, odom_imu)
            header = Header()
            header.stamp = stamp
            header.frame_id = 'imu_link'
            observed = points + [new_structure]
            if i == 0:
                observed.append(temporary_obstacle)
            # Two endpoint hits establish self occupancy evidence. In each of
            # the seven later keyframes, construct rays through both old voxels
            # and return beyond them. This guarantees free-space evidence is
            # actually measured along each candidate voxel rather than relying
            # on incidental random background rays.
            if i < 2:
                observed.extend([repeatedly_hit_old, neighbor_witness])
            else:
                # base->livox is +0.15 m and imu<-livox is -0.05 m, so the
                # shared LiDAR origin is at base x + 0.15 m in this fixture.
                sensor_origin = (position + 0.15, 0.0, 0.0)
                observed.extend([
                    free_ray_endpoint(sensor_origin, repeatedly_hit_old[:3]),
                    free_ray_endpoint(sensor_origin, neighbor_protected_old[:3]),
                ])
            imu_map = inverse(odom_imu)  # new mapping map is initialized as odom
            source_points = [apply(imu_map, [x, y, z]) + [intensity]
                             for x, y, z, intensity in observed]
            cloud = point_cloud2.create_cloud(header, fields, source_points)
            odom_pub.publish(odom)
            cloud_pub.publish(cloud)
            end = time.monotonic() + 8
            while selected_keyframe_count(backend_diagnostics) < i + 1 and time.monotonic() < end:
                pump(node, 0.1)
            assert selected_keyframe_count(backend_diagnostics) >= i + 1, (
                f'backend did not select keyframe {i + 1}; diagnostics={backend_diagnostics[-8:]}')
        if os.environ.get('LIO_CHECK_BRANCHES'):
            events = [json.loads(message) for message in backend_diagnostics]
            sources = [e['source_points'] for e in events if e.get('scope') == 'localization_scan']
            stored = [e['input_point_count'] for e in events if e.get('selected')]
            assert sources and stored and min(stored) > max(sources), (sources, stored)
            print('PASS: NDT source counts', sources, 'stored counts', stored)
        end = time.monotonic() + 30
        while len(corrections) < 6 and time.monotonic() < end:
            pump(node, 0.1)
        assert len(corrections) >= 6, (
            f'only {len(corrections)} map->odom corrections; recent statuses={statuses[-12:]}')
        assert all((m.header.frame_id, m.child_frame_id) == ('map', 'odom')
                   for m in corrections), 'backend correction frame contract changed'
        assert abs(corrections[-1].transform.translation.x) < 0.35, (
            'non-zero base-to-IMU lever arm changed the map->odom prior')
        assert_map_to_odom_tf(node, tf_buffer)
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
        assert response.success, f'{response.message}; backend statuses={statuses[-12:]}'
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
        assert near(static_points, repeatedly_hit_old), (
            'current self-neighbor protection behavior changed: the old voxel hit twice is '
            'expected to remain until the self-offset bug is fixed')
        assert near(static_points, neighbor_protected_old), (
            'an old voxel with a repeatedly hit adjacent voxel must remain protected')
        assert near(static_points, new_structure), 'stable new structure missing from static PCD'
        assert not near(static_points, temporary_obstacle), 'temporary obstacle entered static PCD'
        assert 'removed_old_voxels ' in metadata and 'excluded_new_voxels ' in metadata
        counts = dict(line.split(' ', 1) for line in metadata.splitlines() if ' ' in line)
        assert 1 <= int(counts['removed_old_voxels']) <= 5, counts
        assert int(counts['added_new_voxels']) > 0, counts
        assert int(counts['excluded_new_voxels']) > 0, counts
        import csv
        with (saved[0].parent / 'static_voxel_evidence.csv').open(newline='') as f:
            evidence = list(csv.DictReader(f))

        def evidence_at(point):
            key = tuple(math.floor(struct.unpack('<f', struct.pack('<f', point[i]))[0] / 0.3)
                        for i in range(3))
            rows = [row for row in evidence if tuple(
                int(row[name]) for name in ('voxel_x', 'voxel_y', 'voxel_z')) == key]
            assert len(rows) == 1, (point, key, rows)
            return rows[0]

        self_evidence = evidence_at(repeatedly_hit_old)
        assert self_evidence['hit_keyframe_count'] == '2', self_evidence
        assert int(self_evidence['free_keyframe_count']) >= 5, self_evidence
        assert self_evidence['nearby_reobserved'] == '1', self_evidence
        assert self_evidence['retained'] == '1', self_evidence
        self_hit_ids = set(self_evidence['hit_keyframe_ids'].split(';'))
        self_free_ids = set(self_evidence['free_keyframe_ids'].split(';'))
        assert len(self_hit_ids) == 2 and len(self_free_ids) >= 5, self_evidence
        assert self_hit_ids.isdisjoint(self_free_ids), self_evidence

        neighbor_evidence = evidence_at(neighbor_protected_old)
        witness_evidence = evidence_at(neighbor_witness)
        assert neighbor_evidence['hit_keyframe_count'] == '0', neighbor_evidence
        assert int(neighbor_evidence['free_keyframe_count']) >= 5, neighbor_evidence
        assert neighbor_evidence['nearby_reobserved'] == '1', neighbor_evidence
        assert witness_evidence['hit_keyframe_count'] == '2', witness_evidence
        assert neighbor_evidence['retained'] == '1', neighbor_evidence
        assert len(set(neighbor_evidence['free_keyframe_ids'].split(';'))) >= 5, neighbor_evidence
        print('PASS:', response.message, 'corrections=', len(corrections))

        proc.terminate()
        proc.communicate(timeout=5)

        # Load the map with a second device whose LiDAR/IMU mount differs in
        # translation and rotation. The incoming synthetic cloud is already in
        # each device's IMU frame, as cloud_registered_body is after FAST-LIO's
        # own calibrated LiDAR-to-IMU conversion.
        corrections.clear()
        statuses.clear()
        localization_base_lidar = (
            rotation_from_rpy(0.03, 0.21, -0.04), [0.31, -0.03, 0.48])
        localization_lidar_imu = (
            rotation_from_rpy(-0.02, 0.04, 0.06), [0.06, 0.02, -0.04])
        localization_base_imu = compose(localization_base_lidar, localization_lidar_imu)
        assert max(abs(localization_base_imu[1][i] - mapping_base_imu[1][i])
                   for i in range(3)) > 0.1
        assert max(abs(localization_base_imu[0][row][col] - mapping_base_imu[0][row][col])
                   for row in range(3) for col in range(3)) > 0.1
        static_tf.sendTransform([
            transform_message('base_link', 'livox_frame', localization_base_lidar),
            transform_message('livox_frame', 'imu_link', localization_lidar_imu),
        ])
        pump(node, 0.5)
        assert tf_buffer.can_transform('base_link', 'imu_link', Time()), (
            'updated localization static TF was not received')
        actual_base_imu = tf_buffer.lookup_transform('base_link', 'imu_link', Time())
        expected_translation = localization_base_imu[1]
        assert max(abs(actual_base_imu.transform.translation.x - expected_translation[0]),
                   abs(actual_base_imu.transform.translation.y - expected_translation[1]),
                   abs(actual_base_imu.transform.translation.z - expected_translation[2])) < 1e-5, (
            'localization did not receive the second device mount')
        localization_cmd = [os.environ['LIO_BACKEND_BINARY'], '--ros-args',
                            '-p', 'mode:=localization',
                            '-p', 'map_path:=' + str(saved[0]),
                            '-p', 'map_frame:=map', '-p', 'odom_frame:=odom',
                            '-p', 'base_frame:=base_link', '-p', 'imu_frame:=imu_link',
                            '-p', 'initial_pose_search_xy:=0.02',
                            '-p', 'initial_pose_search_yaw_deg:=0.5',
                            '-p', 'lidar_frame:=livox_frame']
        if os.environ.get('LIO_CHECK_STATS'):
            localization_cmd.extend(['-p', 'performance_statistics_enabled:=true',
                                     '-p', 'performance_statistics_period_s:=0.5',
                                     '-p', 'diagnostics_enabled:=true'])
        proc = subprocess.Popen(localization_cmd, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True)
        end = time.monotonic() + 10
        while (odom_pub.get_subscription_count() == 0 or
               cloud_pub.get_subscription_count() == 0 or
               initial_pub.get_subscription_count() == 0) and time.monotonic() < end:
            pump(node, 0.1)
        assert min(odom_pub.get_subscription_count(), cloud_pub.get_subscription_count(),
                   initial_pub.get_subscription_count()) > 0, 'localization subscriptions unavailable'
        first_localization = Odometry()
        first_localization.header.frame_id = 'odom'
        first_localization.header.stamp = node.get_clock().now().to_msg()
        first_localization.child_frame_id = 'imu_link'
        set_pose_from_transform(first_localization.pose.pose, localization_base_imu)
        for _ in range(3):
            odom_pub.publish(first_localization)
            pump(node, 0.1)
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = node.get_clock().now().to_msg()
        initial.pose.pose.orientation.w = 1.0
        send_initialpose_until_ready(node, initial_pub, initial, statuses)
        for i in range(3):
            position = i * 0.1
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.header.stamp = stamp
            odom.child_frame_id = 'imu_link'
            odom_base = (rotation_from_rpy(0.0, 0.0, 0.0), [position, 0.0, 0.0])
            odom_imu = compose(odom_base, localization_base_imu)
            set_pose_from_transform(odom.pose.pose, odom_imu)
            header = Header()
            header.stamp = stamp
            header.frame_id = 'imu_link'
            map_imu = odom_imu  # initialpose is map->base_link at the origin
            imu_map = inverse(map_imu)
            source_points = [apply(imu_map, [x, y, z]) + [intensity]
                             for x, y, z, intensity in points]
            cloud = point_cloud2.create_cloud(header, fields, source_points)
            odom_pub.publish(odom)
            cloud_pub.publish(cloud)
            pump(node, 1)
        assert corrections, 'existing-map localization did not publish map->odom'
        assert all((m.header.frame_id, m.child_frame_id) == ('map', 'odom')
                   for m in corrections), 'localization correction frame contract changed'
        final_correction = corrections[-1].transform
        translation = final_correction.translation
        assert math.sqrt(translation.x ** 2 + translation.y ** 2 + translation.z ** 2) < 0.35, (
            'different mount changed the base_link initialpose/map-to-odom alignment')
        rotation = final_correction.rotation
        rotation_angle = 2.0 * math.atan2(
            math.sqrt(rotation.x ** 2 + rotation.y ** 2 + rotation.z ** 2),
            abs(rotation.w))
        assert rotation_angle < 0.2, (
            f'different mount changed the base_link orientation semantics: {rotation_angle} rad')
        assert_map_to_odom_tf(node, tf_buffer)
        print('PASS: different-extrinsic mapping/localization; existing-map localization corrections=',
              len(corrections))
        if os.environ.get('LIO_CHECK_STATS'):
            import re
            proc.terminate()
            logs = proc.communicate(timeout=5)[0]
            for stage, count in [('ndt_target', 1), ('ndt_align', 3), ('overlap', 3)]:
                counts = re.findall(r'perf online\.' + stage + r' n=(\d+)', logs)
                assert sum(map(int, counts)) == count, logs
            print('PASS: one target build for initial search and three localization scans')

        # Reuse the saved geometry from a second runtime namespace and the
        # second device's distinct mount. Metadata frame labels describe the
        # geometry convention; runtime TF names are supplied by this robot.
        b_ns = 'robot_B'
        b_corrections, b_statuses = [], []
        b_odom_pub = node.create_publisher(Odometry, f'/{b_ns}/Odometry', 10)
        b_cloud_pub = node.create_publisher(PointCloud2, f'/{b_ns}/cloud_registered_body', 10)
        b_initial_pub = node.create_publisher(PoseWithCovarianceStamped, f'/{b_ns}/initialpose', 10)
        node.create_subscription(TransformStamped, f'/{b_ns}/map_to_odom',
                                 b_corrections.append, 10)
        node.create_subscription(String, f'/{b_ns}/backend_status',
                                 lambda m: b_statuses.append(m.data), status_qos)
        static_tf.sendTransform([
            transform_message(f'{b_ns}/base_link', f'{b_ns}/livox_frame', localization_base_lidar),
            transform_message(f'{b_ns}/livox_frame', f'{b_ns}/imu_link', localization_lidar_imu),
        ])
        b_cmd = [os.environ['LIO_BACKEND_BINARY'], '--ros-args', '-r', f'__ns:=/{b_ns}',
                 '-p', 'mode:=localization', '-p', 'map_path:=' + str(saved[0]),
                 '-p', f'map_frame:={b_ns}/map', '-p', f'odom_frame:={b_ns}/odom',
                 '-p', f'base_frame:={b_ns}/base_link', '-p', f'imu_frame:={b_ns}/imu_link',
                 '-p', f'lidar_frame:={b_ns}/livox_frame',
                 '-p', 'initial_pose_search_xy:=0.02', '-p', 'initial_pose_search_yaw_deg:=0.5']
        b_proc = subprocess.Popen(b_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            end = time.monotonic() + 10
            while (min(b_odom_pub.get_subscription_count(), b_cloud_pub.get_subscription_count(),
                       b_initial_pub.get_subscription_count()) == 0 and time.monotonic() < end):
                pump(node, 0.1)
            assert min(b_odom_pub.get_subscription_count(), b_cloud_pub.get_subscription_count(),
                       b_initial_pub.get_subscription_count()) > 0, (
                'robot_B backend did not accept a PCD with robot_A runtime frame metadata')
            b_base_imu = localization_base_imu
            first_b = Odometry()
            first_b.header.frame_id = f'{b_ns}/odom'
            first_b.header.stamp = node.get_clock().now().to_msg()
            first_b.child_frame_id = f'{b_ns}/imu_link'
            set_pose_from_transform(first_b.pose.pose, b_base_imu)
            for _ in range(3):
                b_odom_pub.publish(first_b)
                pump(node, 0.1)
            b_initial = PoseWithCovarianceStamped()
            b_initial.header.frame_id = f'{b_ns}/map'
            b_initial.header.stamp = node.get_clock().now().to_msg()
            b_initial.pose.pose.orientation.w = 1.0
            send_initialpose_until_ready(node, b_initial_pub, b_initial, b_statuses)
            for _ in range(3):
                stamp = node.get_clock().now().to_msg()
                odom = Odometry()
                odom.header.frame_id = f'{b_ns}/odom'
                odom.header.stamp = stamp
                odom.child_frame_id = f'{b_ns}/imu_link'
                set_pose_from_transform(odom.pose.pose, b_base_imu)
                header = Header()
                header.stamp = stamp
                header.frame_id = f'{b_ns}/imu_link'
                source_points = [apply(inverse(b_base_imu), p[:3]) + [p[3]] for p in points]
                b_cloud_pub.publish(point_cloud2.create_cloud(header, fields, source_points))
                b_odom_pub.publish(odom)
                pump(node, 0.6)
            assert b_corrections, 'robot_B did not process its initialpose against the shared PCD'
            def stamp_key(message):
                return (message.header.stamp.sec, message.header.stamp.nanosec)
            end = time.monotonic() + 4
            while time.monotonic() < end and sum(
                    stamp_key(message) == (stamp.sec, stamp.nanosec)
                    for message in b_corrections) < 2:
                pump(node, 0.1)
            assert sum(stamp_key(message) == (stamp.sec, stamp.nanosec)
                       for message in b_corrections) >= 2, (
                'robot_B final scan did not publish its pre/post-match correction pair')
            assert all((m.header.frame_id, m.child_frame_id) == (f'{b_ns}/map', f'{b_ns}/odom')
                       for m in b_corrections), 'robot_B correction used robot_A runtime frames'
            b_delta = b_corrections[-1].transform.translation
            assert math.sqrt(b_delta.x ** 2 + b_delta.y ** 2 + b_delta.z ** 2) < 0.35, (
                'robot_B mount or namespace changed shared PCD coordinates')

            # A cloud that cannot align must leave the previous global
            # correction intact while publishing the status for this sample.
            accepted = b_corrections[-1]
            accepted_t = accepted.transform.translation
            accepted_r = accepted.transform.rotation
            rejected_count = len(b_corrections)
            rejected_status_start = len(b_statuses)
            stamp = node.get_clock().now().to_msg()
            bad_odom = Odometry()
            bad_odom.header.frame_id = f'{b_ns}/odom'
            bad_odom.header.stamp = stamp
            bad_odom.child_frame_id = f'{b_ns}/imu_link'
            set_pose_from_transform(bad_odom.pose.pose, b_base_imu)
            bad_header = Header()
            bad_header.stamp = stamp
            bad_header.frame_id = f'{b_ns}/imu_link'
            map_imu = compose(transform_tuple(accepted), b_base_imu)
            imu_map = inverse(map_imu)
            bad_points = [apply(imu_map, [p[0] + 50.0, p[1] - 40.0, p[2] + 20.0]) + [p[3]]
                          for p in points]
            b_odom_pub.publish(bad_odom)
            b_cloud_pub.publish(point_cloud2.create_cloud(bad_header, fields, bad_points))
            end = time.monotonic() + 8
            while time.monotonic() < end and not (
                    len(b_statuses) > rejected_status_start and
                    b_statuses[-1] in ('localization_rejected',
                                       'localization_rejected_initialpose_range') and
                    sum(stamp_key(message) == (stamp.sec, stamp.nanosec)
                        for message in b_corrections) >= 2):
                pump(node, 0.1)
            assert (len(b_statuses) > rejected_status_start and
                    b_statuses[-1] in ('localization_rejected',
                                       'localization_rejected_initialpose_range') and
                    sum(stamp_key(message) == (stamp.sec, stamp.nanosec)
                        for message in b_corrections) >= 2), (
                f'bad cloud did not exercise timestamped NDT rejection: '
                f'{b_statuses[-8:]} corrections={len(b_corrections)-rejected_count}')
            assert len(b_corrections) > rejected_count, (
                'rejected NDT sample did not republish the held map -> odom correction')
            held = b_corrections[-1].transform
            assert math.sqrt((held.translation.x - accepted_t.x) ** 2 +
                             (held.translation.y - accepted_t.y) ** 2 +
                             (held.translation.z - accepted_t.z) ** 2) < 1e-6, (
                f'failed NDT changed map -> odom translation: before '
                f'{(accepted_t.x, accepted_t.y, accepted_t.z)}, after '
                f'{(held.translation.x, held.translation.y, held.translation.z)}; '
                f'statuses={b_statuses[-8:]}')
            # A held correction must be bit-for-bit repeatable. The matrix
            # returned by float NDT can give a quaternion with norm != 1.
            assert held.rotation == accepted_r, (held.rotation, accepted_r)
            def components(q):
                return q.x, q.y, q.z, q.w
            a, b = components(held.rotation), components(accepted_r)
            quaternion_dot = abs(sum(x * y for x, y in zip(a, b))) / (math.hypot(*a) * math.hypot(*b))
            assert quaternion_dot > 1.0 - 1e-8, (
                f'failed NDT changed map -> odom rotation: {accepted_r} -> {held.rotation}, dot={quaternion_dot}')
            print('PASS: failed NDT retains and republishes the last valid map -> odom correction')
        finally:
            b_proc.terminate()
            try:
                b_output, _ = b_proc.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                b_proc.kill()
                b_output, _ = b_proc.communicate()
            if b_proc.returncode not in (-15, -2, 0) or os.environ.get('LIO_DEBUG'):
                print('ROBOT_B BACKEND OUTPUT:', b_output[-3000:])
        print('PASS: robot_B reused the shared PCD with its own namespace and sensor mount')
    finally:
        if 'node' in locals():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        adapter_output = ''
        if adapter_proc is not None:
            adapter_proc.terminate()
            try:
                adapter_output, _ = adapter_proc.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                adapter_proc.kill()
                adapter_output, _ = adapter_proc.communicate()
        proc.terminate()
        try:
            output, _ = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            output, _ = proc.communicate()
        if proc.returncode not in (-15, -2, 0) or os.environ.get('LIO_DEBUG'):
            print('BACKEND OUTPUT:', output[-3000:])
        if os.environ.get('LIO_DEBUG'):
            print('TF ADAPTER OUTPUT:', adapter_output[-3000:])
