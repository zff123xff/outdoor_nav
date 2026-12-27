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
    map_from_enu, compose, inverse, pose_transform, write_pose)
from builtin_interfaces.msg import Time
from robot_launch.ev_covariance import rotate_anchor_covariance
from robot_launch.lio_imu_propagation import matrix_quat, rotation

NAMES = ['EKF2_EV_CTRL', 'EKF2_GPS_CTRL']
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
        self.ready = False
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

    def fresh(self, stamp, limit):
        age = (self.get_clock().now().nanoseconds-stamp_ns(stamp))*1e-9
        return 0 <= age <= limit

    def on_state(self,m):
        was_connected = self.state is not None and self.state.connected
        self.state,self.state_at=m,time.monotonic()
        if not m.connected:
            self.origin_ok = self.ready = False
            if was_connected: self.blocked = True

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
            return
        stamp=stamp_ns(m.header.stamp)
        if stamp<=self.last_lio_stamp or (self.last_lio_stamp and stamp-self.last_lio_stamp>1_500_000_000):
            self.correction = None
            self.ready = False
            self.blocked = True
        self.last_lio_stamp=stamp
        self.lio_at=time.monotonic()

    def on_initial(self,_):
        self.have_initial=True
        self.ready=False
        self.correction=None

    def on_correction(self,m):
        c=m.correction
        if not m.valid:
            self.correction=None
            self.ready=False
            self.epoch=m.epoch
            self.last_correction_stamp=0
            return
        stamp=stamp_ns(c.header.stamp)
        if (c.header.frame_id!=self.map or c.child_frame_id!=self.internal or stamp<self.started
                or (self.epoch==m.epoch and stamp<=self.last_correction_stamp)):
            return
        until=stamp_ns(m.valid_until)
        now_ns = self.get_clock().now().nanoseconds
        if stamp > now_ns or (until and until <= now_ns):
            return
        t,q=c.transform.translation,c.transform.rotation
        p=np.array([t.x,t.y,t.z])
        quat=np.array([q.x,q.y,q.z,q.w])
        if not np.all(np.isfinite(p)) or not np.all(np.isfinite(quat)) or abs(np.linalg.norm(quat)-1)>.01:
            return
        if not np.isfinite([m.anchor.x, m.anchor.y, m.anchor.z]).all():
            return
        try:
            cov = rotate_anchor_covariance(m.covariance, self.M_E[0].T)
        except (ValueError, np.linalg.LinAlgError):
            return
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
            self.preview_at=time.monotonic()
        except ValueError:
            self.preview=None

    def on_odom(self,m):
        if m.header.frame_id!=self.odom or m.child_frame_id!=self.base or not self.fresh(m.header.stamp,.3):
            return
        try:
            pose=pose_transform(m.pose.pose)
        except ValueError:
            return
        stamp=stamp_ns(m.header.stamp)
        if self.last_raw_stamp and (stamp < self.last_raw_stamp or
                np.linalg.norm(pose[1]-self.last_odom[1])>5.):
            self.blocked=True
            self.ready=False
            self.correction=None
        if stamp<=self.last_raw_stamp:
            return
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

    def configure(self,ev):
        now=time.monotonic()
        target=(5 if ev==4 and not self.allow_writes and self.original[0]==5 else ev,self.original[1] if self.gps else 0) if self.original is not None else None
        if self.pending is not None:
            if not self.pending.done():
                if now-self.pending_since>8.:
                    self.pending.cancel()
                    self.pending=None
                    self.blocked=True
                return bool(self.pending_kind=='read' and self.actual==target and target is not None
                            and now-self.last_read<3. and not self.blocked)
            try:
                response=self.pending.result()
                if self.pending_kind=='read':
                    if len(response.values)!=2 or any(v.type!=2 for v in response.values):
                        raise ValueError('Required PX4 EKF2 parameters are unavailable')
                    self.actual=tuple(v.integer_value for v in response.values)
                    self.last_read=now
                    if self.original is None:
                        self.original=self.actual
                elif not response.success:
                    raise ValueError('PX4 rejected parameter update')
            except Exception as e:
                self.get_logger().error(str(e))
                self.blocked=True
            self.pending=None
        if self.blocked:
            return False
        if self.actual is None or now-self.last_read>1.:
            self.read_parameters()
            return bool(self.actual==target and target is not None and now-self.last_read<3.)
        target=(5 if ev==4 and not self.allow_writes and self.original[0]==5 else ev,self.original[1] if self.gps else 0)
        if self.gps and target[1]==0:
            self.blocked=True
            self.get_logger().error('GPS fusion profile was disabled before session; restore verified GPS settings')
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
                if self.correction is not None: self.blocked=True
                self.correction=None
            elif self.count_publishers('localization_correction')!=1:
                status='WAITING_BACKEND'
                if self.correction is not None: self.blocked=True
                self.correction=None
            else:
                if self.correction is not None and self.correction_until and self.correction_until<self.get_clock().now().nanoseconds:
                    self.correction=None
                if not self.velocity_configured:
                    self.velocity_configured=self.configure(4)
                    status='FCU_CONFIGURING_VELOCITY'
                elif self.correction is None:
                    if not self.configure(4):
                        status='FCU_CONFIGURING_VELOCITY'
                    else:
                        status='WAIT_INITIAL_POSE'
                        if self.wait_initial_since is None:
                            self.wait_initial_since=now
                        if not self.have_initial and not self.auto_attempted and now-self.wait_initial_since<3.:
                            self.auto_attempted=self.send_initial()
                else:
                    # Stream independent position before enabling fusion. Actual
                    # position samples must be observed before admission.
                    self.publish_lease()
                    if not self.configure(5):
                        status='FCU_CONFIGURING_POSITION'
                    elif (self.estimator is not None and now-self.estimator_at<1.5
                          and now-self.raw_at<.3 and now-self.preview_at<.3 and self.preview is not None
                          and self.estimator.attitude_status_flag and self.estimator.velocity_horiz_status_flag
                          and self.estimator.pos_horiz_abs_status_flag
                          and np.linalg.norm(self.preview[1][:2]-self.last_odom[1][:2])<2.):
                        self.ready=True
                        status='NAV_READY'
                    else:
                        status='WAIT_FCU_ESTIMATE'
        self.health_pub.publish(Int32(data=int(self.ready)))
        self.status_pub.publish(String(data=status))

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
        if not self.set_param.service_is_ready():
            return
        for index,value in enumerate((4,self.original[1])):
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
