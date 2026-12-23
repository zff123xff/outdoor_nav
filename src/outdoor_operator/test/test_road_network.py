import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from road_network_io import parse_net, from_json, load_graph, save_net
from road_network_editor import RoadEditor

REFERENCE = """map:
0 default
lla_mode:
0
node:
0 4 9 13.6999998092651 -15 0 nan nan nan
2 0 0 14.3 6 2 nan 4 nan
edge:
11 5 6 0 2 7
"""

class RoadTest(unittest.TestCase):
    def test_exact_tokens_and_json(self):
        g = parse_net(REFERENCE)
        self.assertEqual(g.to_text(),REFERENCE)
        self.assertEqual(from_json(g.to_json('robot_7/map')).to_text(),REFERENCE)
        with self.assertRaises(ValueError):
            parse_net(REFERENCE.replace('0 2 7','0 3 7'))

    def test_edit_save_reload_and_dirty(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor()
            e.load(d)
            e.set_mode('add')
            e.pick(20,30)
            self.assertEqual(e.graph.nodes[3][5],'0')
            e.set_mode('connect')
            e.pick(14.3,6)
            e.pick(20,30)
            self.assertEqual(len(e.graph.edges),2)
            self.assertTrue(e.dirty)
            with self.assertRaises(ValueError):
                e.load(d/'other')
            e.set_mode('move')
            e.pick(20,30)
            e.pick(21,31)
            self.assertEqual(e.graph.xy(3),(21,31))
            e.set_mode('select')
            e.pick(21,31)
            e.remove()
            self.assertEqual(len(e.graph.nodes),2)
            self.assertEqual(len(e.graph.edges),1)
            e.undo()
            self.assertEqual(len(e.graph.edges),2)
            e.save()
            self.assertFalse(e.dirty)
            self.assertEqual(load_graph(d)[0].to_text(),e.graph.to_text())
            self.assertEqual(e.graph.nodes[2][5],'2')
            self.assertEqual(e.graph.edges[11][-1],'7')

    def test_external_change_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor();e.load(d);e.set_mode('add');e.pick(2,3)
            changed=REFERENCE.replace('14.3 6','14.3 8')
            (d/'net.yaml').write_text(changed)
            with self.assertRaises(ValueError):
                e.save()
            self.assertEqual((d/'net.yaml').read_text(),changed)

    def test_edge_select_remove_empty_and_legacy(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            g, source=load_graph(d)
            self.assertFalse(g.nodes)
            self.assertEqual(source,'')
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor();e.load(d)
            e.pick(14,-4.5)
            self.assertEqual(e.selected,('edge',11))
            e.remove()
            self.assertFalse(e.graph.edges)
            self.assertEqual(len(e.graph.nodes),2)
            e.load(d,discard=True)
            self.assertEqual(len(e.graph.edges),1)
            (d/'net.yaml').unlink()
            (d/'road_network.json').write_text(json.dumps(dict(version=1,frame_id='map',
                nodes=[dict(id='n_1',x=0,y=0),dict(id='2',x=1,y=1)],
                edges=[dict(id='e_1',**{'from':'n_1','to':'2'})])))
            g,source=load_graph(d)
            self.assertEqual(source,'road_network.json')
            self.assertEqual(len(g.edges),1)
            save_net(d/'net.yaml',g)
            self.assertEqual(load_graph(d)[1],'net.yaml')
            self.assertTrue((d/'road_network.json').exists())

if __name__=='__main__':
    unittest.main()
