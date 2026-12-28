"""One real navigation session: origin confirmation, NDT lease, FCU fusion.

No TF broadcasting here. The nav2_input_bridge owns the only dynamic public TF.
A dead session cannot renew the hardware bridge's position lease.
"""
import math
import time
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from mavros_msgs.msg import State, EstimatorStatus
from mavros_msgs.srv import ParamSetV2
from nav_msgs.msg import Odometry
from nav2_msgs.msg import LocalizationCorrection
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Int32, String
from multi_goal_to_gp_goal.coordinates import lla_to_enu
from robot_launch.continuous_localization_math import (
    map_from_enu, compose, inverse, pose_transform, write_pose, heading_error_deg)
from builtin_interfaces.msg import Time
from robot_launch.ev_covariance import rotate_anchor_covariance
from robot_launch.position_jump_recovery import PositionJumpRecovery, horizontal_distance_m
from robot_launch.lio_imu_propagation import matrix_quat, rotation

NAMES = ['EKF2_EV_CTRL', 'EKF2_GPS_CTRL']
EV_VELOCITY_ONLY = 4
EV_POSITION_VELOCITY = 5
EV_POSITION_VELOCITY_YAW = 13
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec

class ContinuousLocalization(Node):
    def __init__(self):
        super().__init__('continuous_localization')
        ns = self.get_namespace().strip('/')
        self.map = ns+'/map'
        self.odom = ns+'/odom'
        self.base = ns+'/base_link'
        self.internal = ns+'/lio_internal'
        self.declare_parameter('reference_origin', [0.,0.,0.])
        self.declare_parameter('map_from_enu', [0.,0.,0.,0.])
        self.declare_parameter('fuse_gps', True)
        self.declare_parameter('allow_fcu_parameter_writes', False)
        self.fuse_external_yaw = self.declare_parameter('fuse_external_yaw', True).value
        self.position_profile = (EV_POSITION_VELOCITY_YAW if self.fuse_external_yaw
                                 else EV_POSITION_VELOCITY)
        self.heading_limit_deg = self.declare_parameter('max_heading_error_deg', 20.).value
        if not 0. < self.heading_limit_deg < 180.:
            raise ValueError('Invalid navigation heading error limit')
        self.origin = tuple(self.get_parameter('reference_origin').value)
        self.M_E = map_from_enu(self.get_parameter('map_from_enu').value)
        self.gps = self.get_parameter('fuse_gps').value
        self.allow_writes = self.get_parameter('allow_fcu_parameter_writes').value
        if not all(math.isfinite(x) for x in self.origin) or abs(self.origin[0])>90 or abs(self.origin[1])>180:
            raise ValueError('Invalid FCU reference origin')
        self.started = self.get_clock().now().nanoseconds
        self.state = None
        self.state_at = self.origin_at = self.estimator_at = self.preview_at = -math.inf
        self.origin_ok = False
        self.origin_requested = False
        self.last_origin_write = -math.inf
        self.estimator = None
        self.preview = None
        self.fix = None
        self.last_odom = None
        self.last_raw_stamp = 0
        self.raw_at = -math.inf
        self.lio_at = -math.inf
        self.last_lio_stamp = 0
        self.correction = None
        self.epoch = None
        self.last_correction_stamp = 0
        self.have_initial = False
        self.velocity_configured = False
        self.auto_attempted = False
        self.wait_initial_since = None
        self.blocked = False
        self.blocked_reason = ''
        self.last_fusion_status = None
        self.last_diagnostic_at = -math.inf
        self.diagnostic_times = {}
        self.ready = False
        self.ever_ready = False
        self.jump_recovery = PositionJumpRecovery()
        self.preview_stamp = 0
        self.lease_started_ns = None
        self.lease_has_preview = False
        self.original = None
        self.actual = None
        self.pending = None
        self.pending_since = 0.
        self.last_read = -math.inf
        self.get_params = self.create_client(GetParameters, 'mavros/param/get_parameters')
        self.set_param = self.create_client(ParamSetV2, 'mavros/param/set')
        self.origin_pub = self.create_publisher(GeoPointStamped,'mavros/set_gp_origin',1)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped,'initialpose',10)
        self.lease_pub = self.create_publisher(LocalizationCorrection,'navigation/enu_from_lio',1)
        self.odom_pub = self.create_publisher(Odometry,'navigation/fused_odom',10)
        self.health_pub = self.create_publisher(Int32,'localization_state',10)
        self.status_pub = self.create_publisher(String,'navigation/fusion_status',LATCHED)
        self.create_subscription(State,'mavros/state',self.on_state,qos_profile_sensor_data)
        self.create_subscription(EstimatorStatus,'mavros/estimator_status',self.on_estimator,qos_profile_sensor_data)
        self.create_subscription(GeoPointStamped,'mavros/gp_origin',self.on_origin,10)
        self.create_subscription(NavSatFix,'mavros/global_position/raw/fix',self.on_fix,qos_profile_sensor_data)
        self.create_subscription(Odometry,'mavros/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Odometry,'Odometry',self.on_lio,qos_profile_sensor_data)
        self.create_subscription(Odometry,'lio_velocity/position_preview',self.on_preview,qos_profile_sensor_data)
        self.create_subscription(LocalizationCorrection,'localization_correction',self.on_correction,LATCHED)
        self.create_subscription(PoseWithCovarianceStamped,'initialpose',self.on_initial,10)
        self.timer=self.create_timer(.1,self.tick)

    def fresh(self, stamp, limit, future_tolerance=0.):
        ns = stamp_ns(stamp)
        age = (self.get_clock().now().nanoseconds-ns)*1e-9
        return ns > 0 and -future_tolerance <= age <= limit

    def warn_throttled(self, key, message, interval=5.):
        now = time.monotonic()
        if now - self.diagnostic_times.get(key, -math.inf) >= interval:
            self.diagnostic_times[key] = now
            self.get_logger().warning(message)

    def latch_blocked(self, reason, detail):
        # Preserve the first cause; later symptoms must not hide it.
        if not self.blocked:
            self.blocked_reason = reason
            self.get_logger().error(
                f'[FUSION_BLOCKED] reason={reason} ros_ns={self.get_clock().now().nanoseconds} '
                f'{detail}')
        self.blocked = True

    def position_delta_xy(self):
        if self.preview is None or self.last_odom is None:
            return math.inf
        return horizontal_distance_m(self.preview[1], self.last_odom[1])

    def heading_error(self):
        if self.preview is None or self.last_odom is None:
            return math.inf
        return heading_error_deg(self.preview[0], self.last_odom[0])

    def log_fusion_status(self, status, now):
        changed = status != self.last_fusion_status
        if not changed and (status == 'NAV_READY' or now-self.last_diagnostic_at < 5.):
            return
        previous = self.last_fusion_status
        self.last_fusion_status = status
        self.last_diagnostic_at = now
        estimator = self.estimator
        flags = (None if estimator is None else (
            bool(estimator.attitude_status_flag),
            bool(estimator.velocity_horiz_status_flag),
            bool(estimator.pos_horiz_abs_status_flag)))
        delta = self.position_delta_xy()
        delta_z = (float(abs(self.preview[1][2]-self.last_odom[1][2]))
                   if self.preview is not None and self.last_odom is not None else math.nan)
        delta_3d = (float(np.linalg.norm(self.preview[1]-self.last_odom[1]))
                    if self.preview is not None and self.last_odom is not None else math.nan)
        detail = (
            f'ros_ns={self.get_clock().now().nanoseconds} '
            f'blocked_reason={self.blocked_reason or "none"} '
            f'jump_recovery={self.jump_recovery.active} '
            f'jump_stamp_ns={self.jump_recovery.stamp_ns} '
            f'jump_stable_s={self.jump_recovery.stable_duration(now):.3f} '
            f'fcu_connected={bool(self.state is not None and self.state.connected)} '
            f'fcu_armed={bool(self.state is not None and self.state.armed)} '
            f'fcu_age_s={now-self.state_at:.3f} origin_ok={self.origin_ok} '
            f'origin_age_s={now-self.origin_at:.3f} '
            f'lio_age_s={now-self.lio_at:.3f} lio_stamp_ns={self.last_lio_stamp} '
            f'raw_odom_age_s={now-self.raw_at:.3f} raw_odom_stamp_ns={self.last_raw_stamp} '
            f'preview_age_s={now-self.preview_at:.3f} preview_stamp_ns={self.preview_stamp} '
            f'estimator_age_s={now-self.estimator_at:.3f} estimator_flags(att,vel_h,pos_abs)={flags} '
            f'position_delta_xy_m={delta:.3f} '
            f'position_delta_3d_m={delta_3d:.3f} '
            f'position_delta_z_m={delta_z:.3f} '
            f'heading_error_deg={self.heading_error():.3f} '
            f'heading_limit_deg={self.heading_limit_deg:.1f} '
            f'correction_present={self.correction is not None} '
            f'correction_stamp_ns={self.last_correction_stamp} epoch={self.epoch} '
            f'correction_publishers={self.count_publishers("localization_correction")} '
            f'ekf_actual={self.actual} ekf_original={self.original} '
            f'ev_velocity_profile={EV_VELOCITY_ONLY} ev_position_profile={self.position_profile} '
            f'fuse_external_yaw={self.fuse_external_yaw} lease_has_preview={self.lease_has_preview} '
            f'allow_fcu_parameter_writes={self.allow_writes} '
            f'pending={getattr(self, "pending_kind", None) if self.pending is not None else None}')
        if changed:
            self.get_logger().info(f'[FUSION_STATUS] {previous or "START"} -> {status} {detail}')
        else:
            self.get_logger().warning(f'[FUSION_WAIT] status={status} {detail}')

    def on_state(self,m):
        was_connected = self.state is not None and self.state.connected
        self.state,self.state_at=m,time.monotonic()
        if not m.connected:
            self.origin_ok = self.ready = False
            if was_connected:
                self.latch_blocked('FCU_DISCONNECTED', 'MAVROS connected changed true -> false')

    def on_origin(self,m):
        if not self.origin_requested:
            return
        x = (m.position.latitude,m.position.longitude,m.position.altitude)
        try:
            e,n,u=lla_to_enu(*x,*self.origin)
            matches=math.hypot(e,n)<=.05 and abs(u)<=.05
        except (ValueError, OverflowError):
            matches=False
        self.origin_ok = bool(matches)
        self.origin_at = time.monotonic()
        if not matches:
            self.warn_throttled('origin_mismatch',
                f'[FUSION_ORIGIN_MISMATCH] expected={self.origin} received={x} '
                'horizontal_and_vertical_tolerance_m=0.05')
            self.ready = False
            self.correction = None
            self.have_initial = False
            self.auto_attempted = False
            self.wait_initial_since = None

    def on_estimator(self,m):
        self.estimator,self.estimator_at=m,time.monotonic()

    def on_fix(self,m):
        self.fix=m

    def on_lio(self,m):
        if m.header.frame_id != self.internal or not self.fresh(m.header.stamp,.5):
            self.warn_throttled('lio_rejected',
                f'[FUSION_LIO_REJECTED] frame={m.header.frame_id} expected={self.internal} '
                f'stamp_ns={stamp_ns(m.header.stamp)} '
                f'age_s={(self.get_clock().now().nanoseconds-stamp_ns(m.header.stamp))*1e-9:.3f} limit_s=0.5')
            return
        stamp=stamp_ns(m.header.stamp)
        if stamp<=self.last_lio_stamp or (self.last_lio_stamp and stamp-self.last_lio_stamp>1_500_000_000):
            self.correction = None
            self.ready = False
            reason = 'LIO_STAMP_NONINCREASING' if stamp <= self.last_lio_stamp else 'LIO_STAMP_GAP'
            self.latch_blocked(reason,
                f'previous_stamp_ns={self.last_lio_stamp} stamp_ns={stamp} '
                f'delta_s={(stamp-self.last_lio_stamp)*1e-9:.6f} gap_limit_s=1.5')
        self.last_lio_stamp=stamp
        self.lio_at=time.monotonic()

    def reset_lease_admission(self):
        self.lease_started_ns = None
        self.lease_has_preview = False

    def on_initial(self,_):
        self.reset_lease_admission()
        self.have_initial=True
        self.ready=False
        self.correction=None

    def on_correction(self,m):
        c=m.correction
        if not m.valid:
            self.reset_lease_admission()
            self.warn_throttled('correction_invalid',
                f'[FUSION_CORRECTION_REJECTED] reason=invalid epoch={m.epoch}')
            self.correction=None
            self.ready=False
            self.epoch=m.epoch
            self.last_correction_stamp=0
            return
        stamp=stamp_ns(c.header.stamp)
        if (c.header.frame_id!=self.map or c.child_frame_id!=self.internal or stamp<self.started
                or (self.epoch==m.epoch and stamp<=self.last_correction_stamp)):
            self.warn_throttled('correction_frame_stamp',
                f'[FUSION_CORRECTION_REJECTED] reason=frame_or_stamp '
                f'frame={c.header.frame_id}->{c.child_frame_id} expected={self.map}->{self.internal} '
                f'stamp_ns={stamp} started_ns={self.started} previous_stamp_ns={self.last_correction_stamp} '
                f'epoch={m.epoch} previous_epoch={self.epoch}')
            return
        until=stamp_ns(m.valid_until)
        now_ns = self.get_clock().now().nanoseconds
        if stamp > now_ns or (until and until <= now_ns):
            self.warn_throttled('correction_deadline',
                f'[FUSION_CORRECTION_REJECTED] reason=future_or_expired '
                f'stamp_ns={stamp} now_ns={now_ns} valid_until_ns={until}')
            return
        t,q=c.transform.translation,c.transform.rotation
        p=np.array([t.x,t.y,t.z])
        quat=np.array([q.x,q.y,q.z,q.w])
        if not np.all(np.isfinite(p)) or not np.all(np.isfinite(quat)) or abs(np.linalg.norm(quat)-1)>.01:
            self.warn_throttled('correction_pose', '[FUSION_CORRECTION_REJECTED] reason=invalid_pose')
            return
        if not np.isfinite([m.anchor.x, m.anchor.y, m.anchor.z]).all():
            self.warn_throttled('correction_anchor', '[FUSION_CORRECTION_REJECTED] reason=invalid_anchor')
            return
        try:
            cov = rotate_anchor_covariance(m.covariance, self.M_E[0].T)
        except (ValueError, np.linalg.LinAlgError) as e:
            self.warn_throttled('correction_covariance',
                f'[FUSION_CORRECTION_REJECTED] reason=covariance error={e!r}')
            return
        if self.correction is None or self.epoch != m.epoch:
            self.reset_lease_admission()
            self.ready = False
        # Keep quality, pivot and transform from the same accepted scan.
        self.correction=(compose(inverse(*self.M_E), (rotation(quat), p)),
                         m.anchor, cov.ravel().tolist(), c.header.stamp)
        self.epoch=m.epoch
        self.last_correction_stamp=stamp
        self.correction_until=until

    def on_preview(self,m):
        if not self.fresh(m.header.stamp,.3):
            return
        try:
            self.preview=pose_transform(m.pose.pose)
            self.preview_stamp=stamp_ns(m.header.stamp)
            self.preview_at=time.monotonic()
        except ValueError:
            self.preview=None

    def on_odom(self,m):
        if m.header.frame_id!=self.odom or m.child_frame_id!=self.base or not self.fresh(m.header.stamp,.3,.02):
            self.warn_throttled('odom_rejected',
                f'[FUSION_ODOM_REJECTED] frame={m.header.frame_id} child={m.child_frame_id} '
                f'expected={self.odom}->{self.base} stamp_ns={stamp_ns(m.header.stamp)} '
                f'age_s={(self.get_clock().now().nanoseconds-stamp_ns(m.header.stamp))*1e-9:.6f} '
                'max_age_s=0.3 future_tolerance_s=0.02')
            return
        try:
            pose=pose_transform(m.pose.pose)
        except ValueError:
            return
        stamp=stamp_ns(m.header.stamp)
        if self.last_raw_stamp and stamp < self.last_raw_stamp:
            self.latch_blocked('FCU_ODOM_STAMP_BACKWARD',
                f'previous_stamp_ns={self.last_raw_stamp} stamp_ns={stamp} '
                f'delta_s={(stamp-self.last_raw_stamp)*1e-9:.6f}')
            self.ready=False
            self.correction=None
            self.health_pub.publish(Int32(data=0))
            return
        if stamp<=self.last_raw_stamp:
            return
        if self.last_raw_stamp:
            distance = float(np.linalg.norm(pose[1]-self.last_odom[1]))
            if distance>5.:
                # The FCU can reset its ENU estimate when EV fusion starts.
                # Keep the independent map/LIO correction and position lease:
                # dropping them here would prevent the FCU from reconverging.
                # Never export the jumped pose until new observations agree.
                self.ready=False
                self.health_pub.publish(Int32(data=0))
                self.jump_recovery.begin(stamp)
                self.preview=None
                self.preview_stamp=0
                self.preview_at=-math.inf
                self.estimator=None
                self.estimator_at=-math.inf
                self.get_logger().warning(
                    f'[FUSION_ODOM_JUMP] stage={"navigation" if self.ever_ready else "initial"} '
                    f'previous_stamp_ns={self.last_raw_stamp} stamp_ns={stamp} '
                    f'delta_s={(stamp-self.last_raw_stamp)*1e-9:.6f} '
                    f'distance_m={distance:.3f} limit_m=5.0; '
                    'navigation readiness revoked; retaining independent correction for recovery')
        self.last_raw_stamp=stamp
        self.last_odom=pose
        self.raw_at=time.monotonic()
        if not self.ready:
            return
        # Map and public odom are deliberately identical; this is a real SE(3)
        # change of coordinates from FCU ENU, not a frame-name relabel.
        write_pose(m.pose.pose,compose(self.M_E,pose))
        R=self.M_E[0]
        J=np.zeros((6,6))
        J[:3,:3]=J[3:,3:]=R
        C=np.array(m.pose.covariance).reshape(6,6)
        if not np.all(np.isfinite(C)):
            return
        m.pose.covariance=(J@C@J.T).ravel().tolist()
        self.odom_pub.publish(m)

    def read_parameters(self):
        if not self.get_params.service_is_ready():
            return
        self.pending=self.get_params.call_async(GetParameters.Request(names=NAMES))
        self.pending_kind='read'
        self.pending_since=time.monotonic()

    def write_parameter(self,index,value):
        if not self.set_param.service_is_ready():
            return
        req=ParamSetV2.Request(force_set=False,param_id=NAMES[index],
                              value=ParameterValue(type=2,integer_value=int(value)))
        self.pending=self.set_param.call_async(req)
        self.pending_kind='write'
        self.pending_since=time.monotonic()
        self.actual=None

    def parameter_target(self, ev):
        if self.original is None:
            return None
        # In read-only deployments an already enabled position profile can
        # remain configured while the pose lease is absent (NaN pose/yaw).
        # Never claim that a mismatching profile is ready for navigation.
        if (ev == EV_VELOCITY_ONLY and not self.allow_writes
                and self.original[0] in (EV_POSITION_VELOCITY, self.position_profile)):
            ev = self.original[0]
        return ev, self.original[1] if self.gps else 0

    def configure(self,ev):
        now=time.monotonic()
        target=self.parameter_target(ev)
        if self.pending is not None:
            if not self.pending.done():
                if now-self.pending_since>8.:
                    self.pending.cancel()
                    self.pending=None
                    self.latch_blocked('FCU_PARAM_TIMEOUT',
                        f'operation={self.pending_kind} elapsed_s={now-self.pending_since:.3f} target={target}')
                return bool(self.pending_kind=='read' and self.actual==target and target is not None
                            and now-self.last_read<3. and not self.blocked)
            try:
                response=self.pending.result()
                if self.pending_kind=='read':
                    if len(response.values)!=2 or any(v.type!=2 for v in response.values):
                        raise ValueError(f'Required PX4 EKF2 parameters are unavailable: '
                                         f'names={NAMES} types={[v.type for v in response.values]}')
                    self.actual=tuple(v.integer_value for v in response.values)
                    self.last_read=now
                    if self.original is None:
                        self.original=self.actual
                elif not response.success:
                    raise ValueError('PX4 rejected parameter update')
            except Exception as e:
                self.latch_blocked('FCU_PARAM_ERROR',
                    f'operation={self.pending_kind} target={target} error={e!r}')
            self.pending=None
        if self.blocked:
            return False
        if self.actual is None or now-self.last_read>1.:
            self.read_parameters()
            return bool(self.actual==target and target is not None and now-self.last_read<3.)
        target=self.parameter_target(ev)
        if self.gps and target[1]==0:
            self.latch_blocked('GPS_FUSION_DISABLED',
                f'GPS fusion profile was disabled before session; restore verified GPS settings; original={self.original}')
            return False
        # Never enable a new mode on an armed FCU before explicit verification.
        for i in range(2):
            if self.actual[i]!=target[i]:
                if not self.allow_writes or self.state.armed:
                    return False
                self.write_parameter(i,target[i])
                return False
        return True

    def send_initial(self):
        m=self.fix
        if (m is None or self.last_odom is None or self.estimator is None
                or time.monotonic()-self.estimator_at>1.5 or time.monotonic()-self.raw_at>.3
                or not self.estimator.attitude_status_flag or not self.fresh(m.header.stamp,1.)
                or m.status.status<0 or m.position_covariance_type==0):
            return False
        C=m.position_covariance
        if not all(math.isfinite(v) and 0<v<=.25 for v in (C[0],C[4])):
            return False
        p=lla_to_enu(m.latitude,m.longitude,m.altitude,*self.origin)
        if not all(math.isfinite(x) for x in p):
            return False
        pose=PoseWithCovarianceStamped()
        pose.header.frame_id=self.map
        pose.header.stamp=self.get_clock().now().to_msg()
        write_pose(pose.pose.pose,compose(self.M_E,(self.last_odom[0],np.array(p))))
        pose.pose.covariance=np.diag([C[0],C[4],max(1.,C[8]),.1,.1,.25]).ravel().tolist()
        if self.initial_pub.get_subscription_count()==0:
            return False
        self.initial_pub.publish(pose)
        return True

    def publish_lease(self):
        (R,t), anchor, covariance, stamp = self.correction
        now_ns = self.get_clock().now().nanoseconds
        deadline = now_ns + 500_000_000
        if self.correction_until:
            deadline = min(deadline, self.correction_until)
        m = LocalizationCorrection()
        m.epoch = self.epoch
        m.valid = self.last_correction_stamp <= now_ns < deadline
        m.valid_until = Time(sec=deadline//1_000_000_000, nanosec=deadline%1_000_000_000)
        m.anchor = anchor
        m.covariance = covariance
        c = m.correction
        c.header.frame_id = self.map  # MAVROS ENU convention
        c.header.stamp = stamp  # renew only the deadline, never the observation
        c.child_frame_id = self.internal
        c.transform.translation.x,c.transform.translation.y,c.transform.translation.z=map(float,t)
        q = c.transform.rotation
        q.x,q.y,q.z,q.w = map(float,matrix_quat(R))
        self.lease_pub.publish(m)

    def tick(self):
        now=time.monotonic()
        self.ready=False
        status='WAITING_FCU'
        if self.state is not None and self.state.connected and now-self.state_at<3.:
            if not self.origin_ok or now-self.origin_at>3.:
                self.origin_ok=False
                self.velocity_configured=False
                self.correction=None
                status='WAITING_FCU_ORIGIN'
                if now-self.last_origin_write>=1. and not self.state.armed:
                    msg=GeoPointStamped()
                    msg.header.stamp=self.get_clock().now().to_msg()
                    msg.position.latitude,msg.position.longitude,msg.position.altitude=self.origin
                    self.origin_pub.publish(msg)
                    self.origin_requested=True
                    self.last_origin_write=now
            elif self.blocked:
                status='BLOCKED_RESTART_SESSION'
            elif now-self.lio_at>.5:
                status='WAITING_LIO'
                if self.correction is not None:
                    self.latch_blocked('LIO_RECEIVE_TIMEOUT',
                        f'age_s={now-self.lio_at:.3f} limit_s=0.5 '
                        f'last_stamp_ns={self.last_lio_stamp} correction_stamp_ns={self.last_correction_stamp}')
                self.correction=None
            elif (publisher_count := self.count_publishers('localization_correction'))!=1:
                status='WAITING_BACKEND'
                if self.correction is not None:
                    self.latch_blocked('BACKEND_PUBLISHER_COUNT',
                        f'publishers={publisher_count} expected=1 correction_stamp_ns={self.last_correction_stamp}')
                self.correction=None
            else:
                if self.correction is not None and self.correction_until and self.correction_until<self.get_clock().now().nanoseconds:
                    self.correction=None
                if not self.velocity_configured:
                    self.velocity_configured=self.configure(EV_VELOCITY_ONLY)
                    status='FCU_CONFIGURING_VELOCITY'
                elif self.correction is None:
                    self.reset_lease_admission()
                    if not self.configure(EV_VELOCITY_ONLY):
                        status='FCU_CONFIGURING_VELOCITY'
                    else:
                        status='WAIT_INITIAL_POSE'
                        if self.wait_initial_since is None:
                            self.wait_initial_since=now
                        if not self.have_initial and not self.auto_attempted and now-self.wait_initial_since<3.:
                            self.auto_attempted=self.send_initial()
                else:
                    # Require a newly published, valid pose after granting
                    # this lease before enabling external absolute yaw.
                    if self.lease_started_ns is None:
                        self.lease_started_ns = self.get_clock().now().nanoseconds
                    self.publish_lease()
                    if (self.preview is not None
                            and self.preview_stamp > self.lease_started_ns
                            and now-self.preview_at < .3):
                        self.lease_has_preview = True
                    if not self.lease_has_preview:
                        self.configure(EV_VELOCITY_ONLY)
                        status='WAIT_POSITION_PREVIEW'
                    elif not self.configure(self.position_profile):
                        status='FCU_CONFIGURING_POSITION'
                    elif (self.estimator is not None and now-self.estimator_at<1.5
                          and now-self.raw_at<.3 and now-self.preview_at<.3 and self.preview is not None
                          and self.estimator.attitude_status_flag and self.estimator.velocity_horiz_status_flag
                          and self.estimator.pos_horiz_abs_status_flag
                          and self.position_delta_xy()<2.):
                        if self.heading_error() <= self.heading_limit_deg:
                            self.ready=True
                            status='NAV_READY'
                        else:
                            # Keep sending the position lease; only gate navigation.
                            status='WAIT_FCU_HEADING'
                    else:
                        status='WAIT_FCU_ESTIMATE'
        if (self.correction is None or status in ('WAITING_FCU', 'WAITING_FCU_ORIGIN',
                'WAITING_LIO', 'WAITING_BACKEND', 'BLOCKED_RESTART_SESSION')):
            self.reset_lease_admission()
        if self.jump_recovery.active:
            # The normal EKF/lease/origin/freshness checks above must pass too.
            # Require post-reset horizontal agreement continuously for one
            # second. FCU height and LIO height may have different references.
            estimator_stamp = stamp_ns(self.estimator.header.stamp) if self.estimator is not None else 0
            delta_xy = self.position_delta_xy()
            recovered = self.jump_recovery.update(
                now, self.ready, self.last_raw_stamp, self.preview_stamp, estimator_stamp, delta_xy)
            if recovered:
                self.get_logger().info(
                    f'[FUSION_ODOM_RECOVERED] stage={"navigation" if self.ever_ready else "initial"} '
                    f'jump_stamp_ns={self.jump_recovery.stamp_ns} position_delta_xy_m={delta_xy:.3f}')
            else:
                self.ready=False
                if status in ('NAV_READY', 'WAIT_FCU_ESTIMATE'):
                    status='RECOVERING_FCU_POSITION'
        if self.ready:
            self.ever_ready=True
        self.health_pub.publish(Int32(data=int(self.ready)))
        self.status_pub.publish(String(data=status))
        self.log_fusion_status(status, now)

    def restore(self):
        # Best effort normal shutdown. A crash cannot guarantee FCU parameter
        # restoration; the position lease itself always expires.
        self.timer.cancel()
        self.ready=False
        self.health_pub.publish(Int32(data=0))
        self.lease_pub.publish(LocalizationCorrection())
        if self.original is None or not self.allow_writes:
            return
        if self.pending is not None and not self.pending.done():
            rclpy.spin_until_future_complete(self,self.pending,timeout_sec=2.)
            if not self.pending.done():
                self.get_logger().warning('FCU standby profile not restored: parameter operation still pending; verify in QGC')
                return
        if (self.state is None or not self.state.connected or self.state.armed
                or time.monotonic()-self.state_at >= 3.):
            self.get_logger().warning('FCU standby profile not restored: FCU disconnected, stale or armed; verify in QGC')
            return
        if not self.set_param.service_is_ready():
            self.get_logger().warning('FCU standby profile not restored: parameter service unavailable')
            return
        for index,value in enumerate((EV_VELOCITY_ONLY,self.original[1])):
            future=self.set_param.call_async(ParamSetV2.Request(
                force_set=False,param_id=NAMES[index],
                value=ParameterValue(type=2,integer_value=int(value))))
            rclpy.spin_until_future_complete(self,future,timeout_sec=2.)
            if not future.done() or not future.result().success:
                self.get_logger().error('FCU standby profile restore failed: verify in QGC')

def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=ContinuousLocalization()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        node.restore()
        node.destroy_node()
        rclpy.try_shutdown()
