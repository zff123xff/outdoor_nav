"""ROS adapter for the road draft. Publishes only on changes / explicit refresh."""
import json
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from road_network_editor import RoadEditor


class RoadNetwork:
    def __init__(self, manager):
        self.m = manager
        self.editor = RoadEditor()
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = manager.create_publisher(MarkerArray,'operator/road_network',qos)
        self.state_pub = manager.create_publisher(String,'operator/road_network_state',qos)
        self.sub = manager.create_subscription(PointStamped,'operator/pick_road_node',self.pick,10)
        self.publish()

    def state(self):
        e = self.editor
        return dict(directory=e.directory.relative_to(self.m.workspace).as_posix() if e.directory else '',
                    nodes=len(e.graph.nodes),edges=len(e.graph.edges),mode=e.mode,
                    selected=e.selected,dirty=e.dirty,undo=bool(e.history),error=e.error,
                    source=e.source,previewed=bool(e.directory and self.m.map_preview.directory == e.directory.relative_to(self.m.workspace).as_posix()))

    def publish(self):
        e = self.editor
        self.state_pub.publish(String(data=json.dumps(self.state(),ensure_ascii=False)))
        markers = MarkerArray()
        def marker(ns,i,kind,selected=False):
            m = Marker()
            m.header.frame_id = self.m.frame
            m.header.stamp = self.m.get_clock().now().to_msg()
            m.ns,m.id,m.type = ns,i,kind
            m.pose.orientation.w = 1.
            m.color.r,m.color.g,m.color.b,m.color.a = (1.,.8,.1,1.) if selected else (.2,.6,1.,1.)
            m.frame_locked = True
            return m
        clear = marker('road',0,Marker.SPHERE)
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        # Only the previewed map is rendered; other loaded drafts remain in memory.
        if e.directory and self.m.map_preview.directory == e.directory.relative_to(self.m.workspace).as_posix():
            def point(row):
                return Point(x=float(row[3]),y=float(row[4]),z=float(row[5])+.08)
            for index,(i,row) in enumerate(e.graph.edges.items()):
                m = marker('road_edge',index,Marker.LINE_STRIP,e.selected==('edge',i))
                m.scale.x = .18
                m.points = [point(e.graph.nodes[int(v)]) for v in row[3:5]]
                markers.markers.append(m)
            for index,(i,row) in enumerate(e.graph.nodes.items()):
                m = marker('road_node',index,Marker.SPHERE,e.selected==('node',i))
                m.pose.position = point(row)
                m.scale.x = m.scale.y = m.scale.z = .5
                markers.markers.append(m)
                label = marker('road_label',index,Marker.TEXT_VIEW_FACING)
                label.pose.position = point(row)
                label.pose.position.z += .55
                label.scale.z = .45
                label.text = str(i)
                markers.markers.append(label)
        self.marker_pub.publish(markers)

    def load(self,directory,discard=False):
        try:
            self.editor.load(directory,discard)
        finally:
            self.publish()

    def pick(self,msg):
        e = self.editor
        if not e.directory or e.error or self.m.map_preview.directory != e.directory.relative_to(self.m.workspace).as_posix():
            return
        if msg.header.frame_id not in (self.m.frame,self.m.ns+'/operator_preview'):
            return
        try:
            e.pick(msg.point.x,msg.point.y)
            self.publish()
        except ValueError as exc:
            self.m.get_logger().warning(str(exc))
