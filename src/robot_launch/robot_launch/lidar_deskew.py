"""GPS-mode MID360 deskew using timestamped FCU odometry; publishes no TF."""
from collections import deque
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener, TransformException

from robot_launch.lidar_deskew_math import compensate, normalize


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def xyz(v):
    return np.array([v.x, v.y, v.z], dtype=np.float64)


def quat(q):
    return normalize([q.x, q.y, q.z, q.w])


def cloud_views(msg):
    """Preserve all original fields and padding; view XYZ and timestamp in place."""
    data = bytearray(msg.data)
    fields = {f.name: f for f in msg.fields}
    endian = '>' if msg.is_bigendian else '<'
    types = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8',
             PointField.UINT32: 'u4', PointField.INT32: 'i4'}

    def view(name):
        f = fields[name]
        dtype = np.dtype(endian + types[f.datatype])
        if f.count != 1 or f.offset + dtype.itemsize > msg.point_step:
            raise ValueError('invalid field ' + name)
        return np.ndarray((msg.height, msg.width), dtype=dtype, buffer=data,
                          offset=f.offset, strides=(msg.row_step, msg.point_step))

    if not msg.width or not msg.height or msg.row_step < msg.width * msg.point_step:
        raise ValueError('empty or invalid cloud')
    if any(fields[k].datatype != PointField.FLOAT32 for k in ('x','y','z')):
        raise ValueError('XYZ must be FLOAT32')
    coords = [view(k) for k in ('x','y','z')]
    header = stamp_s(msg.header.stamp)
    if 'timestamp' in fields:
        # Match FAST-LIO mid360_handler: PointXYZRTL FLOAT64 absolute ns;
        # cloud header is the first raw point, not the first retained point.
        if fields['timestamp'].datatype != PointField.FLOAT64:
            raise ValueError('MID360 timestamp must be FLOAT64 absolute ns')
        times = view('timestamp').astype(np.float64).ravel() * 1e-9
    elif 'offset_time' in fields:
        times = header + view('offset_time').astype(np.float64).ravel() * 1e-9
    else:
        raise ValueError('missing per-point timestamp/offset_time')
    if (not np.all(np.isfinite(times)) or len(times) < 2 or not 0 < np.ptp(times) <= .25
            or times.min() < header - 1e-6 or times.max() > header + .25):
        raise ValueError('invalid scan time span')
    return data, coords, times


class LidarDeskew(Node):
    def __init__(self):
        super().__init__('lidar_deskew')
        ns = self.get_namespace().strip('/')
        frame = lambda name: (ns + '/' if ns else '') + name
        self.declare_parameter('input_cloud_topic', 'livox/lidar')
        self.declare_parameter('input_odom_topic', 'mavros/odom')
        self.declare_parameter('output_cloud_topic', 'livox/lidar_deskewed')
        self.declare_parameter('base_frame', frame('base_link'))
        self.declare_parameter('lidar_frame', frame('livox_frame'))
        self.declare_parameter('max_interpolation_gap_s', .08)
        self.declare_parameter('max_wait_s', .25)
        self.declare_parameter('max_odom_speed_mps', 5.)
        self.declare_parameter('max_odom_angular_speed_radps', 12.)
        get = lambda k: self.get_parameter(k).value
        self.base, self.lidar = get('base_frame'), get('lidar_frame')
        self.gap, self.wait = get('max_interpolation_gap_s'), get('max_wait_s')
        self.speed, self.angular = get('max_odom_speed_mps'), get('max_odom_angular_speed_radps')
        self.odom = deque()
        self.pending = deque(maxlen=4)
        self.odom_frame = None
        self.last_warning = 0.
        self.last_info = 0.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PointCloud2, get('output_cloud_topic'), qos_profile_sensor_data)
        self.create_subscription(Odometry, get('input_odom_topic'), self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, get('input_cloud_topic'), self.on_cloud, qos_profile_sensor_data)
        self.create_timer(.01, self.process)

    def warn(self, reason):
        now = time.monotonic()
        if now-self.last_warning >= 2.:
            self.get_logger().warn('[LIDAR_DESKEW_DROP] ' + str(reason))
            self.last_warning = now

    def on_odom(self, msg):
        try:
            if msg.child_frame_id.lstrip('/') != self.base or not msg.header.frame_id:
                raise ValueError('unexpected odometry frame: ' + msg.child_frame_id)
            t, p, q = stamp_s(msg.header.stamp), xyz(msg.pose.pose.position), quat(msg.pose.pose.orientation)
            if t <= 0 or not np.all(np.isfinite(p)):
                raise ValueError('invalid odometry')
            if self.odom and self.odom_frame != msg.header.frame_id:
                self.odom.clear()
                self.pending.clear()
            self.odom_frame = msg.header.frame_id
            if self.odom:
                prev_t, prev_p, prev_q = self.odom[-1]
                dt = t-prev_t
                if dt == 0:
                    return
                angle = 2*np.arccos(np.clip(abs(np.dot(q, prev_q)), 0, 1))
                if dt < 0 or np.linalg.norm(p-prev_p) > self.speed*dt+.05 or angle > self.angular*dt+.05:
                    self.odom.clear()
                    self.pending.clear()
                    self.warn('odometry jump/reset')
            self.odom.append((t,p,q))
            while self.odom and t-self.odom[0][0] > 2.:
                self.odom.popleft()
        except ValueError as exc:
            self.odom.clear()
            self.pending.clear()
            self.warn(exc)

    def on_cloud(self, msg):
        try:
            if msg.header.frame_id != self.lidar:
                raise ValueError('unexpected cloud frame: '+msg.header.frame_id)
            data, coords, times = cloud_views(msg)
            self.pending.append((time.monotonic(), msg, data, coords, times))
        except (ValueError, KeyError, TypeError, BufferError) as exc:
            self.warn(exc)

    def process(self):
        while self.pending:
            received, msg, data, coords, times = self.pending[0]
            if time.monotonic()-received > self.wait:
                self.pending.popleft()
                self.warn('timed out waiting for bracketing odometry/TF')
                continue
            if len(self.odom) < 2 or self.odom[-1][0] < times.max():
                return
            if self.odom[0][0] > times.min():
                self.pending.popleft()
                self.warn('scan before odometry buffer')
                continue
            try:
                tf = self.tf_buffer.lookup_transform(self.base, self.lidar, Time(),
                                                     timeout=Duration(seconds=0.))
            except TransformException:
                return
            self.pending.popleft()
            try:
                stamps, positions, quats = zip(*self.odom)
                points = np.stack([c.ravel() for c in coords], axis=1)
                finite = np.all(np.isfinite(points), axis=1)
                if not np.any(finite):
                    raise ValueError('no finite XYZ')
                # Preserve scan end even if its last point is invalid.
                corrected = compensate(points, times, np.array(stamps), np.array(positions),
                                       np.array(quats), xyz(tf.transform.translation),
                                       quat(tf.transform.rotation), self.gap)
                if not np.all(np.isfinite(corrected[finite])):
                    raise ValueError('nonfinite compensated coordinates')
                for i, c in enumerate(coords):
                    c[:] = corrected[:, i].reshape(c.shape)
                msg.data = bytes(data)
                # TF consumers must use the same reference time as the coordinates.
                end_ns = round(float(times.max()) * 1e9)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(end_ns, 1000000000)
                self.pub.publish(msg)
                now = time.monotonic()
                if now-self.last_info >= 2.:
                    self.get_logger().info(
                        '[LIDAR_DESKEW] points=%d scan_ms=%.2f latency_ms=%.2f' %
                        (len(points), np.ptp(times)*1e3, (now-received)*1e3))
                    self.last_info = now
            except (ValueError, TypeError, OverflowError) as exc:
                self.warn(exc)


def main(args=None):
    rclpy.init(args=args)
    node = LidarDeskew()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
