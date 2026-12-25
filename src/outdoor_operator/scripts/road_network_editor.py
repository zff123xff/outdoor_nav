"""Single in-memory road draft; no navigation or clock dependency."""
from copy import deepcopy
import math
from collections import deque
from road_network_io import RoadGraph, load_graph, save_net


class RoadEditor:
    def __init__(self):
        self.directory = None
        self.graph = RoadGraph()
        self.mode = 'select'
        self.selected = None
        self.history = deque(maxlen=32)
        self.saved = self.graph.to_text()
        self.source = ''
        self.error = ''

    @property
    def dirty(self):
        return self.graph.to_text() != self.saved

    def load(self, directory, discard=False):
        if directory == self.directory and not discard and not self.error:
            return
        if self.dirty and not discard:
            raise ValueError('路网尚未保存；请保存或放弃后切换地图')
        self.directory = directory
        self.graph = RoadGraph()
        self.history.clear()
        self.mode, self.selected, self.source, self.error = 'select', None, '', ''
        self.saved = self.graph.to_text()
        if directory is not None:
            try:
                self.graph,self.source = load_graph(directory)
                self.saved = self.graph.to_text()
            except (ValueError,OSError,TypeError,KeyError) as exc:
                self.error = str(exc)
                raise

    def save(self):
        self.require_graph()
        disk,source = load_graph(self.directory)
        if source != self.source or disk.to_text() != self.saved:
            raise ValueError('路网文件已被外部修改，请放弃草稿并重新加载')
        save_net(self.directory/'net.yaml',self.graph)
        self.saved = self.graph.to_text()
        self.source = 'net.yaml'

    def require_graph(self):
        if self.directory is None or self.error:
            raise ValueError(self.error or '请先加载地图路网')

    def remember(self):
        self.history.append(deepcopy(self.graph))

    def undo(self):
        if self.history:
            self.graph = self.history.pop()
            self.selected = None

    def set_mode(self, mode):
        if mode not in ('select','add','connect','move','delete_node','delete_edge'):
            raise ValueError('Invalid road edit mode')
        self.mode = mode
        # Retain a picked/new node when switching to Connect or Move.
        if mode in ('connect','move') and self.selected and self.selected[0] != 'node':
            self.selected = None
        elif mode in ('add','delete_node','delete_edge'):
            self.selected = None

    def add_node(self,x,y):
        self.remember()
        i = max(self.graph.nodes,default=-1)+1
        self.graph.nodes[i] = [str(i),'0','0',str(x),str(y),'0','nan','nan','nan']
        self.selected = ('node',i)

    def add_edge(self,a,b):
        if a == b:
            return
        self.remember()
        i = max(self.graph.edges,default=-1)+1
        self.graph.edges[i] = [str(i),'0','0',str(a),str(b),'0']
        self.selected = ('edge',i)

    def select_object(self,kind,i):
        self.require_graph()
        objects = self.graph.nodes if kind == 'node' else self.graph.edges if kind == 'edge' else {}
        if i not in objects:
            raise ValueError('路网对象不存在')
        if self.mode in ('delete_node','delete_edge'):
            target = self.mode.split('_')[1]
            if kind != target:
                raise ValueError('请点击要删除的'+('节点' if target == 'node' else '线段'))
            self.selected = (kind,i)
            self.remove(target)
        elif kind == 'node' and self.mode == 'connect' and self.selected and self.selected[0] == 'node':
            self.add_edge(self.selected[1],i)
        else:
            self.selected = (kind,i)

    def delete_or_arm(self,kind):
        """A delete button works with an existing selection or the next click."""
        self.require_graph()
        mode = 'delete_'+kind
        label = '节点' if kind == 'node' else '线段'
        if self.mode == mode:
            self.set_mode('select')
            return '已退出删除'+label+'模式'
        if self.selected and self.selected[0] == kind:
            self.remove(kind)
            return '已删除'+label
        self.set_mode(mode)
        return '请在 3D 中点击要删除的'+label

    def set_gps_reference(self, node, latitude, longitude, altitude):
        self.require_graph()
        if self.selected != ('node', node):
            raise ValueError('请先选中对应路网节点')
        draft = deepcopy(self.graph)
        draft.set_gps_reference(node, latitude, longitude, altitude)
        self.remember()
        self.graph = draft

    def remove_gps_reference(self, node):
        self.require_graph()
        if self.selected != ('node', node) or node not in self.graph.gps_references:
            raise ValueError('请先选中已有 GPS 参考节点')
        self.remember()
        del self.graph.gps_references[node]

    def remove(self,expected_kind=None):
        if self.selected is None or (expected_kind and self.selected[0] != expected_kind):
            if expected_kind:
                raise ValueError('请先选中要删除的'+('节点' if expected_kind == 'node' else '线段'))
            return
        kind,i = self.selected
        self.remember()
        if kind == 'node':
            self.graph.nodes.pop(i)
            self.graph.gps_references.pop(i, None)
            self.graph.edges = {k:r for k,r in self.graph.edges.items() if i not in map(int,r[3:5])}
        else:
            self.graph.edges.pop(i)
        self.selected = None

    def nearest_node(self,x,y):
        return min(((math.hypot(x-a,y-b),i) for i in self.graph.nodes
                    for a,b in [self.graph.xy(i)]),default=(math.inf,None))

    def nearest_edge(self,x,y):
        def distance(row):
            ax,ay = self.graph.xy(int(row[3]))
            bx,by = self.graph.xy(int(row[4]))
            dx,dy = bx-ax,by-ay
            t = max(0,min(1,((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy))) if dx or dy else 0
            return math.hypot(x-ax-t*dx,y-ay-t*dy)
        return min(((distance(r),i) for i,r in self.graph.edges.items()),default=(math.inf,None))

    def pick(self,x,y):
        self.require_graph()
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Invalid map point')
        if self.mode == 'add':
            self.add_node(x,y)
            return
        if self.mode == 'move' and self.selected and self.selected[0] == 'node':
            self.remember()
            self.graph.nodes[self.selected[1]][3:5] = [str(x),str(y)]
            # Moving a control point invalidates its geographic correspondence.
            self.graph.gps_references.pop(self.selected[1], None)
            self.selected = None
            return
        if self.mode in ('delete_node','delete_edge'):
            kind = self.mode.split('_')[1]
            d,i = self.nearest_node(x,y) if kind == 'node' else self.nearest_edge(x,y)
            if d <= .5:
                self.select_object(kind,i)
            return
        # A visible 0.5m picking radius is just UI hit testing, not a navigation constraint.
        d,i = self.nearest_node(x,y)
        if d <= .5:
            self.select_object('node',i)
        elif self.mode == 'select':
            d,i = self.nearest_edge(x,y)
            self.selected = ('edge',i) if d <= .5 else None


def edge_display_endpoints(start,end,clearance=.55):
    """Leave a clickable gap around endpoint nodes, without changing the graph.

    Clearance is measured in the displayed map XY plane; Z is interpolated
    with XY. Very short edges retain a visible middle segment.
    """
    length = math.hypot(end[0]-start[0],end[1]-start[1])
    if not length:
        return start,end
    t = min(clearance/length,.4)
    return (tuple(a+(b-a)*t for a,b in zip(start,end)),
            tuple(b-(b-a)*t for a,b in zip(start,end)))


class RoadMarkerIds:
    """Stable, distinct IDs for native 3D selection, independent of file IDs."""
    def __init__(self):
        self.directory = None
        self.by_object = {}
        self.by_id = {}
        self.next_id = 1_000_000_000

    def sync(self,directory,graph):
        wanted = ({('node',i) for i in graph.nodes} | {('edge',i) for i in graph.edges}) if directory is not None else set()
        removed = {}
        for key,marker_id in list(self.by_object.items()):
            if directory != self.directory or key not in wanted:
                removed[key] = marker_id
                del self.by_object[key]
                del self.by_id[marker_id]
        self.directory = directory
        for key in sorted(wanted):
            if key not in self.by_object:
                marker_id = self.next_id
                self.next_id += 1
                self.by_object[key] = marker_id
                self.by_id[marker_id] = key
        return removed

    def resolve(self,marker_id):
        if marker_id not in self.by_id:
            raise ValueError('未找到当前预览路网对象')
        return self.by_id[marker_id]
