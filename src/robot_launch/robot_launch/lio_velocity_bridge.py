"""Optional GPS-mode-only LIO aiding. Starts in monitor-only mode."""
from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import GPSRAW, State
from std_msgs.msg import String
from std_srvs.srv import SetBool
from robot_launch.lio_velocity_math import HeadingAlignment, velocity_local, yaw_enu, rz


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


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
        self.last_stamp = -math.inf
        self.alignment = HeadingAlignment()
        self.enabled = False
        self.ready = False
        self.valid_stamps = deque(maxlen=32)
        self.reason = 'waiting for inputs'
        self.preview = self.create_publisher(TwistWithCovarianceStamped, 'lio_velocity/preview', 5)
        self.output = self.create_publisher(TwistWithCovarianceStamped, 'mavros/vision_speed/speed_twist_cov', 1)
        self.status = self.create_publisher(String, 'lio_velocity/status', 1)
        self.create_subscription(Odometry, 'gps_lio/odometry', self.on_odom, qos_profile_sensor_data)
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
        elif self.ready and time.monotonic() - self.last_good <= 0.3 and self.output.get_subscription_count() == 1:
            self.enabled = True
            res.success, res.message = True, 'external velocity streaming; verify EKF acceptance'
        else:
            res.success, res.message = False, self.reason + '; require one MAVROS subscriber'
        return res

    def watchdog(self):
        now = time.monotonic()
        if now - self.last_odom > 0.5:
            self.invalid('LIO odometry timeout', reset=True)
        elif not self.connected or now - self.last_state > 3.0:
            self.invalid('MAVROS heartbeat timeout', reset=True)
        elif now - self.last_good > 0.3:
            self.invalid('no fresh accepted speed')
        if self.enabled and self.output.get_subscription_count() != 1:
            self.invalid('MAVROS subscriber absent or duplicated')
        self.status.publish(String(data=f'{ "streaming" if self.enabled else "monitor" }; ready={self.ready}; {self.reason}'))

    def on_odom(self, msg):
        mono = time.monotonic()
        stamp = stamp_s(msg)
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if stamp <= self.last_stamp:
            self.invalid('duplicate or backward LIO stamp', reset=True)
            return
        if mono - self.last_odom > 0.5:
            self.invalid('LIO gap; reacquire stationary heading', reset=True)
        self.last_stamp, self.last_odom = stamp, mono
        if not 0 <= age <= 0.30 or msg.header.frame_id != self.lio_frame or msg.child_frame_id != self.imu_frame:
            self.invalid('stale/future or wrong-frame LIO observation')
            return
        if not self.connected or mono - self.last_state > 3.0 or self.gps is None:
            self.invalid('waiting for FCU and valid raw GPS yaw')
            return
        gps_stamp, gps_yaw, gps_receive = self.gps
        if abs(stamp - gps_stamp) > 0.25 or mono - gps_receive > 0.5:
            self.invalid('GPS yaw not time-aligned')
            return
        try:
            q = msg.pose.pose.orientation
            v, omega = xyz(msg.twist.twist.linear), xyz(msg.twist.twist.angular)
            local, C, heading = velocity_local([q.x, q.y, q.z, q.w], v, omega,
                                                msg.twist.covariance, self.R, self.t, self.ref)
            if np.linalg.norm(local) > 3.0 or np.linalg.norm(omega) > 2.0:
                raise ValueError('speed or angular rate exceeds trial bounds')
            stationary = np.linalg.norm(local) < 0.10 and np.linalg.norm(omega) < 0.10
            offset = self.alignment.update(gps_stamp, gps_yaw, heading, stationary)
            if offset is None:
                self.invalid('waiting for stationary heading alignment')
                return
            A = rz(offset)
            enu, cov = A @ local, A @ C @ A.T
            # Add a conservative yaw-alignment error and velocity noise floor.
            d = np.cross([0., 0., 1.], enu)
            cov += math.radians(5)**2 * np.outer(d, d) + np.eye(3)*0.10**2
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.invalid(str(exc))
            return
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.enu_frame  # velocity vector only, no TF
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, enu)
        full = np.zeros((6, 6))
        full[:3, :3] = cov
        full[3:, 3:] = np.eye(3)*1e6
        out.twist.covariance = full.ravel().tolist()
        self.preview.publish(out)
        self.valid_stamps.append(stamp)
        while self.valid_stamps and stamp - self.valid_stamps[0] > 1.2:
            self.valid_stamps.popleft()
        span = stamp - self.valid_stamps[0]
        hz = (len(self.valid_stamps) - 1) / span if span > 0 else 0.
        self.last_good = mono
        self.ready = span >= 0.8 and hz >= 4.0
        self.reason = f'valid LIO ENU speed, {hz:.1f} Hz' if self.ready else 'waiting for stable >=4 Hz speed'
        if self.enabled and not self.ready:
            self.invalid('valid speed rate below minimum')
        if self.enabled:
            if self.output.get_subscription_count() != 1:
                self.invalid('MAVROS subscriber absent or duplicated')
            else:
                self.output.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LioVelocityBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
