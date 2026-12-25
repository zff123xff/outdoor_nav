"""Read-only static preview independent of localization; pick messages never command motion."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import time

import numpy as np
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster

from cloud_utils import read_pcd
from multi_goal_to_gp_goal.georeference import transform_point
from telemetry_bridge import make_cloud


class MapPreview:
    def __init__(self, manager):
        self.m = manager
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='pcd-preview')
        self.future = None
        self.pending_key = None
        self.cache_key = None
        self.xyz = None
        self.directory = ''
        self.file = ''
        self.last_pick = 0.
        self.anchor = StaticTransformBroadcaster(manager)
        self.frame = self.m.ns + '/operator_preview'
        self.gps_reference_origin = False
        self.gps_origin = None
        self.anchor_message = ''
        self.map_from_preview = None
        self.publish_anchor((0., 0., 0., 0.))
        self.selection_pub = manager.create_publisher(String, 'operator/selection', 10)
        self.initial_pick_sub = manager.create_subscription(
            PoseWithCovarianceStamped, 'operator/pick_initialpose',
            lambda msg: self.pick('initialpose', msg.header, msg.pose.pose), 10)
        self.goal_pick_sub = manager.create_subscription(
            PoseStamped, 'operator/pick_goal',
            lambda msg: self.pick('goal', msg.header, msg.pose), 10)

    def key(self, path):
        stat = path.stat()
        return (str(path), stat.st_mtime_ns, stat.st_size, stat.st_ino)

    def matches_running(self, path):
        return (self.m.running() and self.m.source in ('pcd', 'gps_road')
                and self.m.expected_map == path)

    def publish_anchor(self, transform):
        # Visualization only; preserve original map and localization TFs.
        if transform == self.map_from_preview:
            return
        self.map_from_preview = transform
        x, y, z, yaw = transform
        tf = TransformStamped()
        tf.header.frame_id = self.m.frame
        tf.header.stamp = self.m.get_clock().now().to_msg()
        tf.child_frame_id = self.frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = z
        tf.transform.rotation.z = math.sin(yaw / 2)
        tf.transform.rotation.w = math.cos(yaw / 2)
        self.anchor.sendTransform(tf)

    def sync_anchor(self, graph=None, alignment=None):
        transform = (0., 0., 0., 0.)
        self.gps_origin = None
        self.anchor_message = ''
        if self.gps_reference_origin:
            active_alignment = getattr(self.m, 'gps_road_alignment', None)
            if (active_alignment is not None and self.m.running() and
                    self.m.source == 'gps_road' and self.file and
                    self.m.workspace / self.file == self.m.expected_map):
                transform = tuple(active_alignment['map_from_enu'])
                self.gps_origin = tuple(active_alignment['origin'])
                self.anchor_message = f"GPS 预览原点：节点 {active_alignment['first_node_id']}；使用运行中的 ENU 标定"
            elif graph is not None and graph.gps_references:
                first = next(iter(graph.gps_references))
                x, y, z = map(float, graph.nodes[first][3:6])
                transform = (x, y, z, 0.)
                self.anchor_message = f'GPS 预览原点：节点 {first}；至少两个有效参考节点才能对齐 ENU 朝向'
                if alignment is not None:
                    transform = tuple(alignment['map_from_enu'])
                    self.gps_origin = tuple(alignment['origin'])
                    self.anchor_message = f'GPS 预览原点：节点 {first}；ENU 朝向已对齐'
            else:
                self.anchor_message = '尚无 GPS 参考节点；预览暂用原始地图原点'
        self.publish_anchor(transform)
        gps = getattr(self.m, 'gps_points', None)
        if gps is not None:
            gps.refresh_origin(force=True)

    def set_gps_reference_origin(self, enabled):
        self.gps_reference_origin = enabled
        if self.file:
            self.m.road_network.publish()
        else:
            self.sync_anchor()

    def to_map(self, frame, x, y, z=0., yaw=0.):
        if frame == self.m.frame:
            return x, y, z, yaw
        if frame != self.frame:
            raise ValueError('Unexpected preview frame')
        return (*transform_point(self.map_from_preview, (x, y, z)), yaw + self.map_from_preview[3])

    def publish(self, directory, path, gps_reference_origin=False):
        self.gps_reference_origin = bool(gps_reference_origin)
        self.directory = directory.relative_to(self.m.workspace).as_posix()
        self.file = path.relative_to(self.m.workspace).as_posix()
        try:
            self.m.road_network.load(directory)
        except (ValueError, OSError, TypeError, KeyError) as exc:
            self.sync_anchor()
            self.m.get_logger().warning('Road network preview: ' + str(exc))
        header = Header(frame_id=self.m.frame, stamp=self.m.get_clock().now().to_msg())
        self.m.preview_pub.publish(make_cloud(header, self.xyz))

    def clear(self):
        self.directory = self.file = ''
        self.gps_reference_origin = False
        self.sync_anchor()
        header = Header(frame_id=self.m.frame, stamp=self.m.get_clock().now().to_msg())
        self.m.preview_pub.publish(make_cloud(header, np.empty((0,3), dtype='<f4')))
        self.m.road_network.publish()

    def request(self, directory, path, gps_reference_origin=False):
        key = self.key(path)
        if self.cache_key == key and self.xyz is not None:
            self.publish(directory, path, gps_reference_origin)
            return True, len(self.xyz)
        if self.future is not None:
            if not self.future.done():
                if self.pending_key != key:
                    raise ValueError('A different preview is still loading')
                return False, 0
            future, pending = self.future, self.pending_key
            self.future = self.pending_key = None
            if pending == key:
                xyz = future.result()
                if self.key(path) != key:
                    raise ValueError('PCD changed during preview; reload')
                if len(xyz) == 0:
                    raise ValueError('PCD contains no valid preview points')
                self.xyz, self.cache_key = xyz, key
                self.publish(directory, path, gps_reference_origin)
                return True, len(xyz)
            # Discard a completed request for another map.
        if self.directory or self.file:
            self.clear()
        self.pending_key = key
        # File IO/sampling must not occupy the manager's ROS callback thread.
        self.future = self.worker.submit(read_pcd, path, 60000)
        return False, 0

    def pick(self, kind, header, pose):
        # This is a UI draft only. Do not publish initialpose, invoke an
        # action, or authorize any motion from a client topic.
        if not self.file or header.frame_id not in (self.m.frame, self.m.ns+'/operator_preview'):
            return
        path = self.m.workspace / self.file
        if self.m.external_navigation() or (self.m.running() and not self.matches_running(path)):
            return
        now = time.monotonic()
        if now - self.last_pick < .1:
            return
        p,q = pose.position,pose.orientation
        vals = (p.x,p.y,p.z,q.x,q.y,q.z,q.w)
        if not all(math.isfinite(v) for v in vals) or abs(q.x)>1e-6 or abs(q.y)>1e-6:
            return
        n = math.hypot(q.z,q.w)
        if n<1e-6:
            return
        z,w = q.z/n,q.w/n
        yaw = math.atan2(2*z*w,1-2*z*z)
        x, y, _, yaw = self.to_map(header.frame_id, p.x, p.y, p.z, yaw)
        self.last_pick = now
        self.selection_pub.publish(String(data=json.dumps(dict(
            kind=kind,directory=self.directory,pcd=self.file,x=x,y=y,
            yaw_deg=math.degrees(yaw)),allow_nan=False)))

    def close(self):
        self.worker.shutdown(wait=False,cancel_futures=True)
