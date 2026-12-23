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
        if mode not in ('select','add','connect','move'):
            raise ValueError('Invalid road edit mode')
        self.mode = mode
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

    def remove(self):
        if self.selected is None:
            return
        kind,i = self.selected
        self.remember()
        if kind == 'node':
            self.graph.nodes.pop(i)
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
            self.selected = None
            return
        # A visible 0.5m picking radius is just UI hit testing, not a navigation constraint.
        d,i = self.nearest_node(x,y)
        if d <= .5:
            if self.mode == 'connect' and self.selected and self.selected[0] == 'node':
                self.add_edge(self.selected[1],i)
                if self.selected and self.selected[0] == 'edge':
                    self.selected = None
            else:
                self.selected = ('node',i)
        elif self.mode == 'select':
            d,i = self.nearest_edge(x,y)
            self.selected = ('edge',i) if d <= .5 else None
