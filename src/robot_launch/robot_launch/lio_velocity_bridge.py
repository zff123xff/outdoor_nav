"""Optional GPS-mode-only LIO aiding. Starts in monitor-only mode."""
from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time
from fast_lio.msg import ImuPropagationSeed
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time as RosTime
from robot_launch.lio_imu_propagation import ImuPropagation, matrix_quat, rotation
from mavros_msgs.msg import GPSRAW, State
from std_msgs.msg import String
from std_srvs.srv import SetBool
from robot_launch.lio_velocity_math import HeadingAlignment, velocity_base, velocity_local, yaw_enu, rz


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def xyz(v):
    return [v.x, v.y, v.z]


class LioVelocityBridge(Node):
    def __init__(self):
        super().__init__('lio_velocity_bridge')
        ns = self.get_namespace().strip('/')
        self.declare_parameter('base_imu_R', np.eye(3).flatten().tolist())
        self.declare_parameter('base_imu_T', [0., 0., 0.])
        # Configure reference to FCU's velocity reference point before enabling.
        self.declare_parameter('base_reference_xyz', [0., 0., 0.])
        self.declare_parameter('gps_receiver', 1)
        self.R = np.array(self.get_parameter('base_imu_R').value).reshape(3, 3)
        self.t = np.array(self.get_parameter('base_imu_T').value)
        self.ref = np.array(self.get_parameter('base_reference_xyz').value)
        receiver = self.get_parameter('gps_receiver').value
        if receiver not in (1, 2) or self.ref.shape != (3,) or not np.all(np.isfinite(self.ref)):
            raise ValueError('invalid GPS receiver or reference offset')
        if not np.allclose(self.R.T @ self.R, np.eye(3), atol=1e-6) or np.linalg.det(self.R) < 0 or not np.all(np.isfinite(self.t)):
            raise ValueError('invalid shared IMU mount')
        self.imu_frame = ns + '/imu_link'
        self.lio_frame = ns + '/gps_lio_internal'
        self.enu_frame = ns + '/map'
        self.gps = None
        self.connected = False
        self.last_state = self.last_odom = self.last_good = -math.inf
        self.alignment = HeadingAlignment()
        self.enabled = False
        self.ready = False
        self.valid_stamps = deque(maxlen=128)
        self.reason = 'waiting for inputs'
        self.preview = self.create_publisher(TwistWithCovarianceStamped, 'lio_velocity/preview', 5)
        self.output = self.create_publisher(Odometry, 'mavros/odometry/out', 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.base_frame = ns + '/base_link'
        # Read-only diagnostic velocities at the actual base_link origin.
        # Unlike the FCU input these do not depend on GNSS heading alignment
        # or the configurable FCU measurement reference offset.
        self.monitor_origin = np.zeros(3)
        self.raw_base = self.create_publisher(TwistStamped, 'lio_velocity/raw_base', qos_profile_sensor_data)
        self.propagated_base = self.create_publisher(TwistStamped, 'lio_velocity/propagated_base', qos_profile_sensor_data)
        self.imu_samples = deque(maxlen=256)
        self.propagation = None
        self.imu_offset_ns = 0
        self.last_imu_ns = -1
        self.last_seed_ns = -1
        self.last_output_ns = -1
        self.last_output_mono = -math.inf
        self.status = self.create_publisher(String, 'lio_velocity/status', 1)
        self.create_subscription(ImuPropagationSeed, 'gps_lio/imu_propagation_seed', self.on_seed, qos_profile_sensor_data)
        self.create_subscription(Imu, 'livox/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(GPSRAW, f'mavros/gpsstatus/gps{receiver}/raw', self.on_gps, qos_profile_sensor_data)
        self.create_subscription(State, 'mavros/state', self.on_state, qos_profile_sensor_data)
        self.create_service(SetBool, 'lio_velocity/enable', self.enable)
        self.create_timer(0.1, self.watchdog)

    def invalid(self, reason, reset=False):
        if reset:
            self.alignment.reset()
        if self.enabled:
            self.get_logger().warning('External velocity disabled: ' + reason)
        self.enabled = self.ready = False
        self.valid_stamps.clear()
        self.reason = reason

    def on_state(self, msg):
        self.connected = msg.connected
        self.last_state = time.monotonic()
        if not self.connected:
            self.invalid('FCU disconnected', reset=True)

    def on_gps(self, msg):
        try:
            yaw = yaw_enu(msg.yaw, msg.fix_type)
        except ValueError as exc:
            self.gps = None
            self.invalid(str(exc))
            return
        stamp = stamp_s(msg)
        if self.gps is not None and stamp <= self.gps[0]:
            return
        self.gps = (stamp, yaw, time.monotonic())

    def enable(self, req, res):
        if not req.data:
            self.enabled = False
            res.success, res.message = True, 'monitor-only'
        elif self.ready and time.monotonic() - self.last_good <= 0.10 and self.output.get_subscription_count() == 1 and self.frames_ready():
            self.enabled = True
            res.success, res.message = True, 'external velocity streaming; verify EKF acceptance'
        else:
            res.success, res.message = False, self.reason + '; require one MAVROS subscriber'
        return res

    def watchdog(self):
        now = time.monotonic()
        if now - self.last_odom > 0.25:
            self.invalid('LIO odometry timeout', reset=True)
        elif not self.connected or now - self.last_state > 3.0:
            self.invalid('MAVROS heartbeat timeout', reset=True)
        elif now - self.last_good > 0.10:
            self.invalid('no fresh accepted speed')
        if self.enabled and (self.output.get_subscription_count() != 1 or not self.frames_ready()):
            self.invalid('MAVROS subscriber absent or duplicated')
        self.status.publish(String(data=f'{ "streaming" if self.enabled else "monitor" }; ready={self.ready}; {self.reason}'))

    def frames_ready(self):
        # MAVROS's odometry plugin looks up these static convention transforms.
        # Do not send a packet if either is missing.
        return (self.tf_buffer.can_transform(self.enu_frame+'_ned', self.enu_frame, RosTime())
                and self.tf_buffer.can_transform(self.base_frame+'_frd', self.base_frame, RosTime()))

    def publish_base_monitor(self, publisher, stamp, v, omega):
        # Avoid extra work unless a monitor subscribes. This diagnostic never
        # participates in the FCU send/enable gate, and never refreshes stamps.
        if publisher.get_subscription_count() == 0:
            return
        try:
            body = velocity_base(v, omega, self.R, self.t, self.monitor_origin)
            angular = self.R @ omega
            msg = TwistStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = self.base_frame
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, body)
            msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = map(float, angular)
            publisher.publish(msg)
        except (ValueError, np.linalg.LinAlgError):
            # Bad diagnostic data is absent, not a synthetic zero observation.
            return

    def on_seed(self, msg):
        mono = time.monotonic()
        odom = msg.odometry
        ns = stamp_ns(odom)
        age = (self.get_clock().now().nanoseconds - ns)*1e-9
        if (ns <= self.last_seed_ns or not 0 <= age <= 0.25
                or odom.header.frame_id != self.lio_frame or odom.child_frame_id != self.imu_frame):
            self.propagation = None
            self.invalid('stale/backward or wrong-frame LIO posterior', reset=True)
            return
        if mono - self.last_odom > 0.25:
            self.invalid('LIO posterior gap; reacquire heading', reset=True)
        previous_seed = self.last_seed_ns
        self.last_seed_ns, self.last_odom = ns, mono
        try:
            q = odom.pose.pose.orientation
            offset = round(msg.imu_time_offset_s*1e9)
            if previous_seed >= 0 and offset != self.imu_offset_ns:
                raise ValueError('IMU time offset changed; restart required')
            self.imu_offset_ns = offset
            p = ImuPropagation(ns, [q.x,q.y,q.z,q.w], xyz(odom.twist.twist.linear),
                               odom.twist.covariance, xyz(msg.accelerometer_bias),
                               xyz(msg.gyroscope_bias), xyz(msg.gravity),
                               xyz(msg.boundary_acceleration), xyz(msg.boundary_angular_velocity),
                               msg.acceleration_scale, [msg.attitude_variance,
                               msg.accelerometer_bias_variance,msg.gyroscope_bias_variance,msg.gravity_variance])
            self.publish_base_monitor(self.raw_base, odom.header.stamp,
                                      xyz(odom.twist.twist.linear),
                                      xyz(odom.twist.twist.angular))
            # Replay only the actual IMU samples newer than this posterior,
            # including samples that arrived during LiDAR scan matching.
            for raw_ns, acc, gyr in self.imu_samples:
                ts = raw_ns-offset
                if ts > p.stamp:
                    p.advance(ts, acc, gyr)
            self.propagation = p
        except (ValueError, OverflowError, np.linalg.LinAlgError) as exc:
            self.propagation = None
            self.invalid(str(exc))

    def on_imu(self, msg):
        raw_ns = stamp_ns(msg)
        if msg.header.frame_id != self.imu_frame:
            self.propagation = None
            self.invalid('unexpected IMU frame')
            return
        if raw_ns <= self.last_imu_ns:
            if raw_ns < self.last_imu_ns:
                self.propagation = None
                self.imu_samples.clear()
                self.invalid('backward IMU stamp', reset=True)
            return
        self.last_imu_ns = raw_ns
        acc, gyr = xyz(msg.linear_acceleration), xyz(msg.angular_velocity)
        self.imu_samples.append((raw_ns, acc, gyr))
        p = self.propagation
        if p is None:
            return
        ns = raw_ns-self.imu_offset_ns
        if ns <= p.stamp:
            return
        try:
            p.advance(ns, acc, gyr)
            mono = time.monotonic()
            age = (self.get_clock().now().nanoseconds-ns)*1e-9
            if not 0 <= age <= 0.10:
                raise ValueError('stale/future propagated IMU observation')
            # 40 Hz nominal, actual measurement stamps, never repeat an old sample.
            if ns-self.last_output_ns < 25_000_000 or mono-self.last_output_mono < 0.020:
                return
            self.last_output_ns, self.last_output_mono = ns, mono
            q, v, omega, C = p.observation()
            self.publish_base_monitor(
                self.propagated_base, Time(sec=ns//1_000_000_000, nanosec=ns%1_000_000_000),
                v, omega)
            self.publish_observation(ns, mono, q, v, omega, C)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.propagation = None
            self.invalid(str(exc))

    def publish_observation(self, ns, mono, q, v, omega, C):
        stamp = ns*1e-9
        observation_stamp = Time(sec=ns//1_000_000_000, nanosec=ns%1_000_000_000)
        if not self.connected or mono - self.last_state > 3.0 or self.gps is None:
            self.invalid('waiting for FCU and valid raw GPS yaw')
            return
        gps_stamp, gps_yaw, gps_receive = self.gps
        if abs(stamp - gps_stamp) > 0.25 or mono - gps_receive > 0.5:
            self.invalid('GPS yaw not time-aligned')
            return
        try:
            local, cov_local, heading = velocity_local(q, v, omega, C, self.R, self.t, self.ref)
            if np.linalg.norm(local) > 3.0 or np.linalg.norm(omega) > 2.0:
                raise ValueError('speed or angular rate exceeds trial bounds')
            stationary = np.linalg.norm(local) < 0.10 and np.linalg.norm(omega) < 0.10
            offset = self.alignment.update(gps_stamp, gps_yaw, heading, stationary)
            if offset is None:
                self.invalid('waiting for stationary heading alignment')
                return
            A = rz(offset)
            enu, cov = A @ local, A @ cov_local @ A.T
            # Add a conservative yaw-alignment error and velocity noise floor.
            d = np.cross([0., 0., 1.], enu)
            cov += math.radians(5)**2 * np.outer(d, d) + np.eye(3)*0.10**2
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.invalid(str(exc))
            return
        out = TwistWithCovarianceStamped()
        out.header.stamp = observation_stamp
        out.header.frame_id = self.enu_frame  # velocity vector only, no TF
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, enu)
        full = np.zeros((6, 6))
        full[:3, :3] = cov
        full[3:, 3:] = np.eye(3)*1e6
        out.twist.covariance = full.ravel().tolist()
        self.preview.publish(out)
        if self.valid_stamps and (stamp-self.valid_stamps[-1][0] > 0.10
                                 or mono-self.valid_stamps[-1][1] > 0.10):
            self.invalid('external velocity stream gap')
        self.valid_stamps.append((stamp, mono))
        while self.valid_stamps and stamp - self.valid_stamps[0][0] > 1.2:
            self.valid_stamps.popleft()
        span = stamp - self.valid_stamps[0][0]
        wall_span = mono - self.valid_stamps[0][1]
        hz = (len(self.valid_stamps) - 1) / max(span, wall_span) if span > 0 else 0.
        self.last_good = mono
        self.ready = min(span, wall_span) >= 0.8 and hz >= 30.0
        self.reason = f'valid IMU-propagated LIO speed, {hz:.1f} Hz' if self.ready else 'waiting for stable >=30 Hz speed'
        if self.enabled and not self.ready:
            self.invalid('valid speed rate below minimum')
        if self.enabled:
            if self.output.get_subscription_count() != 1:
                self.invalid('MAVROS subscriber absent or duplicated')
            else:
                # PX4 accepts BODY_FRD velocity: MAVROS converts this FLU
                # child-frame twist. Position is deliberately unknown (NaN).
                # Heading is provided only to describe the orientation; EKF2
                # must enable velocity alone.
                odom = Odometry()
                odom.header.stamp = observation_stamp
                odom.header.frame_id = self.enu_frame
                odom.child_frame_id = self.base_frame
                rot = A @ rotation(q) @ self.R.T
                body = rot.T @ enu
                body_cov = rot.T @ cov @ rot
                qq = matrix_quat(rot)
                odom.pose.pose.position.x = odom.pose.pose.position.y = odom.pose.pose.position.z = float('nan')
                (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                 odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = map(float, qq)
                odom.pose.covariance = (np.eye(6)*1e6).ravel().tolist()
                odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, body)
                odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = map(float, self.R @ omega)
                full[:3,:3] = body_cov
                odom.twist.covariance = full.ravel().tolist()
                if self.frames_ready():
                    self.output.publish(odom)
                else:
                    self.invalid('MAVROS convention transforms unavailable')


def main(args=None):
    rclpy.init(args=args)
    node = LioVelocityBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
