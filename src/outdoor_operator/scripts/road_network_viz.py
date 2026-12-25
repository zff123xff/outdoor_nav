"""ROS adapter for the road draft. Publishes only on changes / explicit refresh."""
import json
from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from road_network_editor import RoadEditor, RoadMarkerIds, edge_display_endpoints


class RoadNetwork:
    def __init__(self, manager):
        self.m = manager
        self.editor = RoadEditor()
        self.ids = RoadMarkerIds()
        self.first_publish = True
        self.geo_cache_key = None
        self.geo_cache = (None, None, '')
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = manager.create_publisher(MarkerArray,'operator/road_network',qos)
        self.state_pub = manager.create_publisher(String,'operator/road_network_state',qos)
        self.sub = manager.create_subscription(PointStamped,'operator/pick_road_node',self.pick,10)
        self.publish()

    def state(self):
        e = self.editor
        refs = [dict(node_id=i, latitude=float(r[1]), longitude=float(r[2]), altitude=float(r[3]))
                for i, r in e.graph.gps_references.items()]
        key = tuple((i, tuple(r), tuple(e.graph.nodes[i][3:6])) for i, r in e.graph.gps_references.items())
        if key != self.geo_cache_key:
            self.geo_cache_key = key
            try:
                from multi_goal_to_gp_goal.georeference import road_reference_frame
                road_alignment = road_reference_frame(e.graph.to_text())
                try:
                    alignment = e.graph.georeference()
                except ValueError:
                    alignment = None
                self.geo_cache = (alignment, road_alignment, '')
            except (ValueError, ImportError) as exc:
                self.geo_cache = (None, None, str(exc))
        alignment, road_alignment, alignment_error = self.geo_cache
        return dict(gps_references=refs, gps_alignment=alignment, gps_road_alignment=road_alignment, gps_alignment_error=alignment_error,
                    directory=e.directory.relative_to(self.m.workspace).as_posix() if e.directory else '',
                    nodes=len(e.graph.nodes),edges=len(e.graph.edges),mode=e.mode,
                    selected=e.selected,dirty=e.dirty,undo=bool(e.history),error=e.error,
                    source=e.source,marker_ids=list(self.ids.by_id),previewed=bool(e.directory and self.m.map_preview.directory == e.directory.relative_to(self.m.workspace).as_posix()))

    def publish(self):
        e = self.editor
        state = self.state()
        visible = state['previewed']
        self.m.map_preview.sync_anchor(e.graph if visible and not e.error else None,
                                       state['gps_road_alignment'] if visible and not e.error else None)
        directory = e.directory if visible else None
        changed_map = self.ids.directory != directory
        removed = self.ids.sync(directory,e.graph)
        self.state_pub.publish(String(data=json.dumps(state,ensure_ascii=False)))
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
        if self.first_publish or changed_map:
            clear = marker('road',0,Marker.SPHERE)
            clear.action = Marker.DELETEALL
            markers.markers.append(clear)
            self.first_publish = False
        for (kind,_),marker_id in removed.items():
            for ns in ('road_node','road_label') if kind == 'node' else ('road_edge',):
                deleted = marker(ns,marker_id,Marker.SPHERE)
                deleted.action = Marker.DELETE
                markers.markers.append(deleted)
        # Only the previewed map is rendered; other loaded drafts remain in memory.
        if visible:
            def point(row):
                return Point(x=float(row[3]),y=float(row[4]),z=float(row[5])+.25)
            for i,row in e.graph.edges.items():
                marker_id = self.ids.by_object[('edge',i)]
                m = marker('road_edge',marker_id,Marker.LINE_STRIP,e.selected==('edge',i))
                m.scale.x = .22
                a,b = [point(e.graph.nodes[int(v)]) for v in row[3:5]]
                # Native 3D selection returns all overlapping objects. Keep
                # the line out of both node hit areas (visual only).
                start,end = edge_display_endpoints((a.x,a.y,a.z),(b.x,b.y,b.z))
                m.points = [Point(x=v[0],y=v[1],z=v[2]) for v in (start,end)]
                markers.markers.append(m)
            for i,row in e.graph.nodes.items():
                marker_id = self.ids.by_object[('node',i)]
                m = marker('road_node',marker_id,Marker.SPHERE,e.selected==('node',i))
                m.pose.position = point(row)
                if i in e.graph.gps_references and e.selected != ('node',i):
                    m.color.r,m.color.g,m.color.b = .2,.9,.3
                m.scale.x = m.scale.y = m.scale.z = .6
                markers.markers.append(m)
                label = marker('road_label',marker_id,Marker.TEXT_VIEW_FACING)
                label.pose.position = point(row)
                label.pose.position.z += .55
                label.scale.z = .45
                label.text = str(i) + (' · GPS' if i in e.graph.gps_references else '')
                markers.markers.append(label)
        self.marker_pub.publish(markers)

    def select_marker(self,marker_id):
        if not self.state()['previewed']:
            raise ValueError('请先预览当前地图')
        self.editor.select_object(*self.ids.resolve(marker_id))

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
            x, y, _, _ = self.m.map_preview.to_map(msg.header.frame_id, msg.point.x, msg.point.y, msg.point.z)
            e.pick(x,y)
            self.publish()
        except ValueError as exc:
            self.m.get_logger().warning(str(exc))
