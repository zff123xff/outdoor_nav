"""Optional GPS-mode-only LIO aiding. Starts in monitor-only mode."""
from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped, TwistWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time
from fast_lio.msg import ImuPropagationSeed
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time as RosTime
from robot_launch.lio_imu_propagation import ImuPropagation, rotation, matrix_quat
from mavros_msgs.msg import State
from std_msgs.msg import String
from std_srvs.srv import SetBool
from robot_launch.lio_velocity_math import velocity_base, velocity_base_with_covariance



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
        self.R = np.array(self.get_parameter('base_imu_R').value).reshape(3, 3)
        self.t = np.array(self.get_parameter('base_imu_T').value)
        self.ref = np.array(self.get_parameter('base_reference_xyz').value)
        if self.ref.shape != (3,) or not np.all(np.isfinite(self.ref)):
            raise ValueError('invalid GPS receiver or reference offset')
        if not np.allclose(self.R.T @ self.R, np.eye(3), atol=1e-6) or np.linalg.det(self.R) < 0 or not np.all(np.isfinite(self.t)):
            raise ValueError('invalid shared IMU mount')
        self.imu_frame = ns + '/imu_link'
        self.lio_frame = ns + '/lio_internal'
        self.enu_frame = ns + '/map'
        self.connected = False
        self.last_state = self.last_odom = self.last_good = -math.inf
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
        self.position_lease = None
        self.position_lease_at = -math.inf
        self.create_subscription(TransformStamped, 'navigation/enu_from_lio',
                                 self.on_position_lease, 1)
        self.position_preview = self.create_publisher(Odometry, 'lio_velocity/position_preview', 1)
        self.create_subscription(ImuPropagationSeed, 'imu_propagation_seed', self.on_seed, qos_profile_sensor_data)
        self.create_subscription(Imu, 'livox/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(State, 'mavros/state', self.on_state, qos_profile_sensor_data)
        self.create_service(SetBool, 'lio_velocity/enable', self.enable)
        self.auto_arm = self.declare_parameter('auto_arm', True).value
        self.create_timer(0.1, self.watchdog)

    def on_position_lease(self, msg):
        # Session heartbeat includes the composed NDT/internal frame correction.
        # An invalid transform or disappearing session immediately loses authority.
        q = msg.transform.rotation
        t = np.array(xyz(msg.transform.translation))
        age = (self.get_clock().now().nanoseconds-stamp_ns(msg))*1e-9
        quat = np.array([q.x,q.y,q.z,q.w])
        if (msg.header.frame_id != self.enu_frame or msg.child_frame_id != self.lio_frame
                or not 0 <= age <= .5 or not np.all(np.isfinite(t))
                or not np.all(np.isfinite(quat)) or abs(np.linalg.norm(quat)-1.) > .01):
            self.position_lease = None
            return
        self.position_lease = (rotation(quat), t)
        self.position_lease_at = time.monotonic()

    def invalid(self, reason):
        if self.enabled:
            self.get_logger().warning('External velocity disabled: ' + reason)
        self.enabled = self.ready = False
        self.position_lease = None
        self.valid_stamps.clear()
        self.reason = reason

    def on_state(self, msg):
        self.connected = msg.connected
        self.last_state = time.monotonic()
        if not self.connected:
            self.invalid('FCU disconnected')

    def enable(self, req, res):
        if not req.data:
            self.enabled = False
            res.success, res.message = True, 'monitor-only'
        elif (self.connected and time.monotonic() - self.last_state <= 3.0
              and self.output.get_subscription_count() == 1 and self.frames_ready()):
            # Enabling only arms the output gate. Each outgoing sample still
            # has to pass the LIO timestamp, frame, speed and covariance checks.
            self.enabled = True
            res.success, res.message = True, 'output armed; waiting for valid LIO samples; verify EKF acceptance'
        else:
            missing = []
            if not self.connected or time.monotonic() - self.last_state > 3.0:
                missing.append('fresh FCU heartbeat')
            if self.output.get_subscription_count() != 1:
                missing.append('exactly one MAVROS subscriber')
            if not self.frames_ready():
                missing.append('MAVROS convention TF')
            res.success, res.message = False, 'waiting for ' + ', '.join(missing)
        return res

    def watchdog(self):
        now = time.monotonic()
        if now - self.last_odom > 0.25:
            self.invalid('LIO odometry timeout')
        elif not self.connected or now - self.last_state > 3.0:
            self.invalid('MAVROS heartbeat timeout')
        elif now - self.last_good > 0.10:
            self.invalid('no fresh accepted speed')
        if (self.auto_arm and not self.enabled and self.connected and now-self.last_state <= 3.
                and self.output.get_subscription_count()==1 and self.frames_ready()):
            self.enabled = True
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
            self.invalid('stale/backward or wrong-frame LIO posterior')
            return
        if mono - self.last_odom > 0.25:
            self.invalid('LIO posterior gap')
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
                               msg.accelerometer_bias_variance,msg.gyroscope_bias_variance,msg.gravity_variance],
                               position=xyz(odom.pose.pose.position), pose_covariance=odom.pose.covariance)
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
                self.invalid('backward IMU stamp')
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
            # 50 Hz nominal, actual measurement stamps, never repeat an old sample.
            if ns-self.last_output_ns < 20_000_000 or mono-self.last_output_mono < 0.015:
                return
            self.last_output_ns, self.last_output_mono = ns, mono
            _, v, omega, C = p.observation()
            self.publish_base_monitor(
                self.propagated_base, Time(sec=ns//1_000_000_000, nanosec=ns%1_000_000_000),
                v, omega)
            self.publish_observation(ns, mono, v, omega, C)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.propagation = None
            self.invalid(str(exc))

    def publish_observation(self, ns, mono, v, omega, C):
        observation_stamp = Time(sec=ns//1_000_000_000, nanosec=ns%1_000_000_000)
        if not self.connected or mono - self.last_state > 3.0:
            self.invalid('waiting for FCU heartbeat')
            return
        try:
            body, body_cov = velocity_base_with_covariance(
                v, omega, C, self.R, self.t, self.ref)
            if np.linalg.norm(body) > 3.0 or np.linalg.norm(omega) > 2.0:
                raise ValueError('speed or angular rate exceeds trial bounds')
            # No world-heading alignment is needed for a body-FLU velocity.
            body_cov = body_cov + np.eye(3) * 0.10**2
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.invalid(str(exc))
            return

        out = TwistWithCovarianceStamped()
        out.header.stamp = observation_stamp
        out.header.frame_id = self.base_frame
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, body)
        full = np.zeros((6, 6))
        full[:3, :3] = body_cov
        full[3:, 3:] = np.eye(3) * 1e6
        out.twist.covariance = full.ravel().tolist()
        self.preview.publish(out)

        stamp = ns * 1e-9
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
        self.reason = (f'valid base_link LIO speed, {hz:.1f} Hz'
                       if self.ready else 'waiting for stable >=30 Hz speed')
        # The stable-window ready flag is diagnostic only; it is not an
        # output gate. Individual samples still pass freshness, frame, speed
        # and covariance validation before they can be published.
        if self.enabled:
            if self.output.get_subscription_count() != 1:
                self.invalid('MAVROS subscriber absent or duplicated')
            elif not self.frames_ready():
                self.invalid('MAVROS convention transforms unavailable')
            else:
                # MAVROS converts child-frame FLU twist to BODY_FRD. Position
                # is unavailable (NaN); orientation is an ignored placeholder.
                # PX4 EKF must fuse external velocity only, never this pose.
                odom = Odometry()
                odom.header.stamp = observation_stamp
                odom.header.frame_id = self.enu_frame
                odom.child_frame_id = self.base_frame
                odom.pose.pose.position.x = float('nan')
                odom.pose.pose.position.y = float('nan')
                odom.pose.pose.position.z = float('nan')
                odom.pose.pose.orientation.w = 1.0
                odom.pose.covariance = (np.eye(6) * 1e6).ravel().tolist()
                odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, body)
                odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = map(float, self.R @ omega)
                full[:3, :3] = body_cov
                odom.twist.covariance = full.ravel().tolist()
                if self.position_lease is not None and mono-self.position_lease_at <= .5 and self.propagation is not None:
                    R_E_L, t_E_L = self.position_lease
                    R_L_I = rotation(self.propagation.q)
                    # The existing configured FCU measurement point is in base axes.
                    lever_I = self.R.T @ (self.ref-self.t)
                    p_E = R_E_L @ (self.propagation.p + R_L_I @ lever_I) + t_E_L
                    R_E_B = R_E_L @ R_L_I @ self.R.T
                    if np.all(np.isfinite(p_E)):
                        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float,p_E)
                        q = matrix_quat(R_E_B)
                        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = map(float,q)
                        # Conservative covariance propagation, including rotating
                        # the posterior's position uncertainty and lever arm.
                        lever = R_L_I @ lever_I
                        skew = np.array([[0.,-lever[2],lever[1]],[lever[2],0.,-lever[0]],[-lever[1],lever[0],0.]])
                        J = np.zeros((6,6))
                        J[:3,:3] = R_E_L
                        J[:3,3:] = -R_E_L @ skew
                        J[3:,3:] = R_E_L
                        pose_cov = J @ self.propagation.pose_cov @ J.T
                        pose_cov = .5*(pose_cov+pose_cov.T)
                        if np.linalg.eigvalsh(pose_cov).min() >= -1e-8:
                            pose_cov += np.diag([.25,.25,1.,1e3,1e3,1e3])
                            odom.pose.covariance = pose_cov.ravel().tolist()
                            self.position_preview.publish(odom)
                        else:
                            odom.pose.pose.position.x = odom.pose.pose.position.y = odom.pose.pose.position.z = float('nan')
                self.output.publish(odom)



def main(args=None):
    rclpy.init(args=args)
    node = LioVelocityBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
