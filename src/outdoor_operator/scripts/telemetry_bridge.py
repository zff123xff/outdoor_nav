#!/usr/bin/env python3
"""Latest-only visualization relays. Never republish stale live frames."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped, PoseArray, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from cloud_utils import sample_xyz


def make_cloud(header, xyz):
    fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i,k in enumerate(('x','y','z'))]
    return PointCloud2(header=header, height=1, width=len(xyz), fields=fields,
                       is_bigendian=False, point_step=12, row_step=12*len(xyz),
                       data=xyz.tobytes(), is_dense=True)


class Telemetry(Node):
    def __init__(self):
        super().__init__('operator_telemetry')
        for k,v in (('cloud_topic','livox/lidar'),('cloud_hz',2.0),('max_points',10000),
                    ('path_hz',5.0),('costmap_hz',2.0),('odom_hz',10.0)):
            self.declare_parameter(k,v)
        self.limit=self.get_parameter('max_points').value
        rates={k:self.get_parameter(k+'_hz').value for k in ('cloud','path','costmap','odom')}
        if (not 100<=self.limit<=20000 or not .2<=rates['cloud']<=5
                or not .2<=rates['path']<=10 or not .2<=rates['costmap']<=5
                or not 1<=rates['odom']<=20):
            raise ValueError('Telemetry limits out of range')
        self.qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latched=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.channels={}
        self.latest={}
        self.marker_cache={}
        self.marker_pub=self.create_publisher(Marker,'telemetry/teb_markers',self.qos)
        self.create_subscription(Marker,'teb_markers',self.receive_marker,self.qos)
        self.last_marker_publish=0.
        self.marker_period=1/rates['path']
        self.add(PointCloud2,self.get_parameter('cloud_topic').value,'operator/live_cloud',
                 rates['cloud'],max_age=1.,transform=self.reduce)
        for typ,src,dst in (
            (Odometry,'odom','telemetry/odom'),
            (Twist,'cmd_vel','telemetry/cmd_vel'),
            (PoseStamped,'mapping/slam/map_pose','telemetry/map_pose'),
            (TransformStamped,'map_to_odom','telemetry/map_to_odom')):
            self.add(typ,src,dst,rates['odom'],max_age=1.)
        for src,dst in (('global_path','telemetry/global_path'),
                        ('plan','telemetry/plan'),
                        ('teb_global_plan','telemetry/teb_global_plan'),
                        ('teb_local_plan','telemetry/teb_local_plan'),
                        ('teb_candidate_plan','telemetry/teb_candidate_plan')):
            self.add(Path,src,dst,rates['path'],max_age=2.)
        # Relay both diagnostics at control cadence so a one-cycle endpoint
        # rejection is not overwritten by the slower path sampler.
        for typ, name in ((Path, 'teb_local_guide'), (MarkerArray, 'teb_endpoint_check')):
            pub = self.create_publisher(typ, 'telemetry/' + name, self.qos)
            self.create_subscription(typ, name, pub.publish, self.qos)
        self.add(PoseArray,'teb_poses','telemetry/teb_poses',rates['path'],max_age=2.)
        for src,dst in (('local_costmap/costmap','telemetry/local_costmap'),
                        ('global_costmap/costmap','telemetry/global_costmap')):
            self.add(OccupancyGrid,src,dst,rates['costmap'],max_age=2.5)
        self.add(OccupancyGrid,'map','telemetry/map',1.,latched=True)
        self.add(OccupancyGrid,'mapping/slam/occupancy_grid','telemetry/mapping_grid',
                 rates['costmap'],latched=True)
        self.create_timer(.05,self.tick)

    def add(self,typ,src,dst,hz,max_age=None,transform=None,latched=False):
        pub=self.create_publisher(typ,dst,self.latched if latched else self.qos)
        self.channels[dst]=dict(pub=pub,period=1/hz,last=0.,age=max_age,
                                transform=transform,latched=latched)
        def receive(msg):
            self.latest[dst]=(time.monotonic(),msg)
        # Reliable transient-local map_server / mapping snapshots; best-effort
        # subscriptions for live data accept both reliable and BE writers.
        self.create_subscription(typ,src,receive,self.latched if latched else self.qos)

    def reduce(self,msg):
        return make_cloud(msg.header,sample_xyz(msg,self.limit))

    def receive_marker(self,msg):
        key=(msg.ns,msg.id)
        if msg.action==Marker.DELETEALL:
            self.marker_cache.clear()
            key=('',-1)
        if len(self.marker_cache)>=256 and key not in self.marker_cache:
            return
        self.marker_cache[key]=(time.monotonic(),msg)

    def tick(self):
        now=time.monotonic()
        for key,ch in self.channels.items():
            if now-ch['last']<ch['period'] or key not in self.latest:
                continue
            if not ch['latched'] and not ch['pub'].get_subscription_count():
                continue
            stamp,msg=self.latest.pop(key)
            if ch['age'] is not None and now-stamp>ch['age']:
                continue
            try:
                out=ch['transform'](msg) if ch['transform'] else msg
                ch['pub'].publish(out)
                ch['last']=now
            except (ValueError,KeyError,TypeError) as exc:
                self.get_logger().warning('Telemetry dropped '+key+': '+str(exc),
                                          throttle_duration_sec=5.)
        if now-self.last_marker_publish>=self.marker_period:
            pending,self.marker_cache=self.marker_cache,{}
            if self.marker_pub.get_subscription_count():
                for stamp,msg in pending.values():
                    if now-stamp<=2.:
                        self.marker_pub.publish(msg)
            self.last_marker_publish=now


def main():
    rclpy.init()
    node=Telemetry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
