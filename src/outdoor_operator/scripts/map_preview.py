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
        return (self.m.running() and self.m.source == 'pcd'
                and self.m.expected_map == path)

    def publish_anchor(self):
        # A visualization-only frame coincident with map. Never connect map
        # to odom/base_link here; only localization owns that correction.
        tf = TransformStamped()
        tf.header.frame_id = self.m.frame
        tf.header.stamp = self.m.get_clock().now().to_msg()
        tf.child_frame_id = self.m.ns + '/operator_preview'
        tf.transform.rotation.w = 1.
        self.anchor.sendTransform(tf)

    def publish(self, directory, path):
        self.publish_anchor()
        header = Header(frame_id=self.m.frame, stamp=self.m.get_clock().now().to_msg())
        self.m.preview_pub.publish(make_cloud(header, self.xyz))
        self.directory = directory.relative_to(self.m.workspace).as_posix()
        self.file = path.relative_to(self.m.workspace).as_posix()

    def clear(self):
        self.directory = self.file = ''
        header = Header(frame_id=self.m.frame, stamp=self.m.get_clock().now().to_msg())
        self.m.preview_pub.publish(make_cloud(header, np.empty((0,3), dtype='<f4')))

    def on_start(self, expected):
        if not self.file:
            return
        if expected is None or self.m.workspace / self.file != expected:
            self.clear()

    def request(self, directory, path):
        if self.m.external_navigation():
            raise ValueError('External navigation is not owned by this manager')
        if self.m.running() and not self.matches_running(path):
            raise ValueError('Only the active PCD map can be previewed during navigation')
        key = self.key(path)
        if self.cache_key == key and self.xyz is not None:
            self.publish(directory, path)
            return True, len(self.xyz)
        self.m.require_idle()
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
                self.publish(directory, path)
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
        self.last_pick = now
        self.selection_pub.publish(String(data=json.dumps(dict(
            kind=kind,directory=self.directory,pcd=self.file,x=p.x,y=p.y,
            yaw_deg=math.degrees(yaw)),allow_nan=False)))

    def close(self):
        self.worker.shutdown(wait=False,cancel_futures=True)
