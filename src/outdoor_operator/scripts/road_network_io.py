"""Read/write the reference net.yaml section format, not YAML."""
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import tempfile
import json


@dataclass
class RoadGraph:
    map_rows: list = field(default_factory=lambda: [['0', 'default']])
    lla_rows: list = field(default_factory=lambda: [['0']])
    nodes: dict = field(default_factory=dict)
    edges: dict = field(default_factory=dict)
    gps_references: dict = field(default_factory=dict)

    def xy(self, node):
        return tuple(float(v) for v in self.nodes[node][3:5])

    def set_gps_reference(self, node, latitude, longitude, altitude):
        values = (latitude, longitude, altitude)
        if node not in self.nodes or not all(math.isfinite(float(v)) for v in values):
            raise ValueError('Invalid GPS reference node/coordinates')
        if abs(float(latitude)) > 90 or abs(float(longitude)) > 180:
            raise ValueError('GPS reference latitude/longitude out of range')
        self.gps_references[node] = [str(node), *[str(float(v)) for v in values]]

    def georeference(self):
        self.validate()
        from multi_goal_to_gp_goal.georeference import solve
        samples = [{'map_xyz': [float(v) for v in self.nodes[i][3:6]],
                    'lla': [float(v) for v in row[1:4]]}
                   for i, row in self.gps_references.items()]
        # GPS-road read requires two distinct valid anchors; report fit error
        # without imposing a fixed baseline or residual threshold here.
        return solve(samples, min_baseline=0., max_rms=None, min_points=2)

    def validate(self):
        for key, row in self.nodes.items():
            if len(row) != 9 or int(row[0]) != key or not all(
                    math.isfinite(float(v)) for v in row[3:6]):
                raise ValueError(f'Invalid node {key}')
        for key, row in self.edges.items():
            if len(row) != 6 or int(row[0]) != key or any(
                    int(v) not in self.nodes for v in row[3:5]) or int(row[3]) == int(row[4]):
                raise ValueError(f'Invalid edge {key}')
        for key, row in self.gps_references.items():
            if (len(row) != 4 or int(row[0]) != key or key not in self.nodes or
                    not all(math.isfinite(float(v)) for v in row[1:]) or
                    abs(float(row[1])) > 90 or abs(float(row[2])) > 180):
                raise ValueError(f'Invalid GPS reference {key}')
        return self

    def to_text(self):
        self.validate()
        blocks = [('map', self.map_rows), ('lla_mode', self.lla_rows),
                  ('node', self.nodes.values()), ('edge', self.edges.values())]
        if self.gps_references:
            blocks.append(('gps_reference', self.gps_references.values()))
        return ''.join(name + ':\n' + ''.join(' '.join(r) + '\n' for r in rows)
                       for name, rows in blocks)

    def to_json(self, frame):
        # The legacy grid editor still uses this representation for raster copies.
        return dict(version=1, frame_id=frame, net_meta=dict(map=self.map_rows, lla_mode=self.lla_rows,
                                                             gps_reference=list(self.gps_references.values())),
                    nodes=[dict(id=str(i), x=float(r[3]), y=float(r[4]), z=float(r[5]),
                                attributes={'net_row':r}) for i,r in self.nodes.items()],
                    edges=[dict(id=str(i), **{'from':r[3], 'to':r[4]},
                                attributes={'net_row':r}) for i,r in self.edges.items()])


def parse_net(text):
    sections = {}
    section = None
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        if line.endswith(':'):
            section = line[:-1]
            if section in sections or section not in ('map','lla_mode','node','edge','gps_reference'):
                raise ValueError('Unknown or repeated net.yaml section: '+section)
            sections[section] = []
        elif section is None:
            raise ValueError('Missing net.yaml section')
        else:
            sections[section].append(line.split())
    if not {'map','lla_mode','node','edge'}.issubset(sections):
        raise ValueError('Missing net.yaml section')
    def records(rows, length):
        out = {}
        for row in rows:
            if len(row) != length:
                raise ValueError('Invalid net.yaml record: '+' '.join(row))
            i = int(row[0])
            if i in out:
                raise ValueError(f'Duplicate ID {i}')
            out[i] = row
        return out
    return RoadGraph(sections['map'], sections['lla_mode'],
                     records(sections['node'],9), records(sections['edge'],6),
                     records(sections.get('gps_reference', []),4)).validate()


def from_json(doc):
    from contracts import validate_road_graph
    validate_road_graph(doc)
    meta = doc.get('net_meta', {})
    graph = RoadGraph(meta.get('map',[['0','default']]), meta.get('lla_mode',[['0']]))
    def ids(items):
        # Preserve numeric IDs, allocate unused IDs for old n_<timestamp> labels.
        used = {int(v['id']) for v in items if v['id'].isdigit() and str(int(v['id'])) == v['id']}
        result = {}
        nxt = 0
        for v in items:
            key = v['id']
            if key.isdigit() and str(int(key)) == key:
                result[key] = int(key)
            else:
                while nxt in used:
                    nxt += 1
                result[key] = nxt
                used.add(nxt)
        return result
    node_ids = ids(doc['nodes'])
    edge_ids = ids(doc['edges'])
    for v in doc['nodes']:
        i = node_ids[v['id']]
        r = list(v.get('attributes',{}).get('net_row', [str(i),'0','0','0','0','0','nan','nan','nan']))
        r[0] = str(i)
        for k, col in [('x',3),('y',4),('z',5)]:
            if float(r[col]) != float(v.get(k,0)):
                r[col] = str(float(v.get(k,0)))
        graph.nodes[i] = r
    for v in doc['edges']:
        i = edge_ids[v['id']]
        r = list(v.get('attributes',{}).get('net_row',[str(i),'0','0','0','0','0']))
        r[0],r[3],r[4] = str(i),str(node_ids[v['from']]),str(node_ids[v['to']])
        graph.edges[i] = r
    for row in meta.get('gps_reference', []):
        if not isinstance(row, list) or len(row) != 4 or str(row[0]) not in node_ids:
            raise ValueError('Invalid GPS reference in road_network.json')
        i = node_ids[str(row[0])]
        if i in graph.gps_references:
            raise ValueError('Duplicate GPS reference')
        graph.gps_references[i] = [str(i), *map(str, row[1:])]
    return graph.validate()


def load_graph(directory):
    from map_store import _regular
    directory = Path(directory)
    for name in ('net.yaml','road_network.json'):
        path = directory/name
        if path.exists() or path.is_symlink():
            raw = _regular(directory,path,4_000_000).read_text()
            return (parse_net(raw) if name == 'net.yaml' else from_json(json.loads(raw))), name
    return RoadGraph(), ''


def save_net(path, graph):
    path = Path(path)
    if path.is_symlink():
        raise ValueError('Symbolic links are not supported for map files')
    data = graph.to_text()
    fd, temp = tempfile.mkstemp(prefix='.road-',dir=path.parent)
    try:
        with os.fdopen(fd,'w') as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp,path)
    finally:
        Path(temp).unlink(missing_ok=True)
