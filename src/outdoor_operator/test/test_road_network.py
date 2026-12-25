import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from road_network_io import parse_net, from_json, load_graph, save_net
from road_network_editor import RoadEditor, RoadMarkerIds, edge_display_endpoints
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'external_pkg/multi_goal_to_gp_goal'))
from multi_goal_to_gp_goal.coordinates import enu_to_lla, lla_to_enu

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

    def test_gps_reference_roundtrip_two_and_many(self):
        g = parse_net(REFERENCE)
        origin = (30.8135729,120.8344527,9.667596)
        import math
        yaw = math.radians(42.)
        c,s = math.cos(yaw),math.sin(yaw)
        with self.assertRaises(ValueError):
            g.georeference()
        for i,row in g.nodes.items():
            x,y,z=map(float,row[3:6])
            g.set_gps_reference(i,*enu_to_lla(c*x-s*y,s*x+c*y,z,*origin))
        output = g.georeference()
        self.assertAlmostEqual(output['map_yaw_deg'],42.,places=4)
        self.assertLess(math.dist(lla_to_enu(*output['reference_origin'].values(),*origin),(0,0,0)),.001)
        for i in range(3,12):
            x,y,z = i*2.,-i*3.,0.
            g.nodes[i]=[str(i),'0','0',str(x),str(y),str(z),'nan','nan','nan']
            g.set_gps_reference(i,*enu_to_lla(c*x-s*y,s*x+c*y,z,*origin))
        self.assertEqual(g.georeference()['calibration']['sample_count'],11)
        self.assertEqual(parse_net(g.to_text()).to_text(),g.to_text())
        self.assertEqual(from_json(g.to_json('robot_1/map')).to_text(),g.to_text())

    def test_gps_reference_invalid_duplicate_and_one_allowed(self):
        one = REFERENCE + 'gps_reference:\n0 30 120 8\n'
        g = parse_net(one)
        self.assertEqual(g.to_text(),one)
        with self.assertRaises(ValueError):
            g.georeference()
        for bad in ('0 30 120 8\n','99 30 120 8\n','2 nan 120 8\n','2 100 120 8\n'):
            with self.assertRaises(ValueError):
                parse_net(one + bad)

    def test_edit_reference_move_delete_and_undo(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor();e.load(d)
            e.select_object('node',0);e.set_gps_reference(0,30.,120.,8.)
            e.select_object('node',2);e.set_gps_reference(2,30.0001,120.,8.)
            self.assertEqual(len(e.graph.gps_references),2)
            e.save(); self.assertEqual(len(load_graph(d)[0].gps_references),2)
            e.set_mode('move');e.pick(5,6)
            self.assertNotIn(2,e.graph.gps_references)
            e.undo();self.assertIn(2,e.graph.gps_references)
            e.set_mode('select');e.select_object('node',2);e.remove_gps_reference(2)
            self.assertNotIn(2,e.graph.gps_references)
            e.undo();e.select_object('node',2);e.remove()
            self.assertNotIn(2,e.graph.gps_references)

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
            self.assertEqual(e.selected,('node',3))
            e.select_object('node',2)
            self.assertEqual(len(e.graph.edges),2)
            self.assertEqual(e.graph.edges[12][3:5],['3','2'])
            self.assertTrue(e.dirty)
            with self.assertRaises(ValueError):
                e.load(d/'other')
            e.set_mode('move')
            e.select_object('node',3)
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

    def test_native_selection_new_old_and_typed_deletion(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor(); e.load(d)
            ids=RoadMarkerIds(); ids.sync(d,e.graph)
            old=ids.by_object[('node',2)]
            original_edge=ids.by_object[('edge',11)]
            e.set_mode('add'); e.pick(20,30)
            ids.sync(d,e.graph)
            new=ids.by_object[('node',3)]
            self.assertNotEqual(new,old)
            self.assertNotEqual(old,original_edge)
            self.assertEqual(ids.by_object[('node',2)],old)
            e.set_mode('connect')
            e.select_object(*ids.resolve(new)) # same node: keep start
            e.select_object(*ids.resolve(old))
            self.assertEqual(e.graph.edges[12][3:5],['3','2'])
            ids.sync(d,e.graph)
            edge=ids.by_object[('edge',12)]
            e.select_object(*ids.resolve(old))
            e.select_object(*ids.resolve(new))
            self.assertEqual(e.graph.edges[13][3:5],['2','3'])
            e.set_mode('select')
            e.select_object(*ids.resolve(edge))
            with self.assertRaises(ValueError):
                e.remove('node')
            e.remove('edge')
            removed=ids.sync(d,e.graph)
            self.assertEqual(removed[('edge',12)],edge)
            self.assertEqual(len(e.graph.nodes),3)
            with self.assertRaises(ValueError):
                ids.resolve(edge)
            e.select_object(*ids.resolve(new))
            e.remove('node')
            ids.sync(d,e.graph)
            self.assertEqual(set(e.graph.edges),{11})
            self.assertEqual(ids.by_object[('edge',11)],original_edge)
            e.undo(); ids.sync(d,e.graph)
            self.assertNotEqual(ids.by_object[('node',3)],new)
            self.assertEqual(e.graph.nodes[3][5],'0')
            self.assertEqual(e.graph.edges[11],parse_net(REFERENCE).edges[11])

    def test_delete_button_without_selection_and_native_pick(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor(); e.load(d)
            e.delete_or_arm('edge')
            self.assertEqual(e.mode,'delete_edge')
            with self.assertRaises(ValueError):
                e.select_object('node',0)
            self.assertEqual(set(e.graph.edges),{11})
            e.select_object('edge',11)
            self.assertFalse(e.graph.edges)
            self.assertEqual(set(e.graph.nodes),{0,2})
            e.undo()
            self.assertEqual(set(e.graph.edges),{11})
            e.delete_or_arm('edge')
            self.assertEqual(e.mode,'select')
            e.select_object('edge',11)
            e.delete_or_arm('edge')
            self.assertFalse(e.graph.edges)
            self.assertEqual(e.mode,'select')

    def test_delete_modes_type_specific_coordinate_pick(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/'net.yaml').write_text(REFERENCE)
            e=RoadEditor(); e.load(d)
            # Clicking near an endpoint in edge-delete mode must never
            # delete the node, even though node hit testing would win.
            e.delete_or_arm('edge')
            e.pick(*e.graph.xy(0))
            self.assertFalse(e.graph.edges)
            self.assertEqual(set(e.graph.nodes),{0,2})
            e.undo()
            e.delete_or_arm('node')
            self.assertEqual(e.mode,'delete_node')
            e.pick(*e.graph.xy(0))
            self.assertEqual(set(e.graph.nodes),{2})
            self.assertFalse(e.graph.edges)
            e.undo()
            self.assertEqual(e.graph.to_text(),REFERENCE)

    def test_edge_display_clearance_preserves_graph(self):
        g=parse_net(REFERENCE)
        before=g.to_text()
        start,end=edge_display_endpoints((0,0,0),(10,0,2))
        self.assertAlmostEqual(start[0],.55)
        self.assertAlmostEqual(end[0],9.45)
        self.assertAlmostEqual(start[2],.11)
        self.assertAlmostEqual(end[2],1.89)
        start,end=edge_display_endpoints((0,0,0),(0,.2,0))
        self.assertAlmostEqual(start[1],.08)
        self.assertAlmostEqual(end[1],.12)
        self.assertEqual(edge_display_endpoints((1,2,0),(1,2,3)),((1,2,0),(1,2,3)))
        self.assertEqual(g.to_text(),before)

    def test_marker_ids_not_reused_when_switching_maps(self):
        g=parse_net(REFERENCE)
        ids=RoadMarkerIds()
        ids.sync('map_a',g)
        previous=set(ids.by_id)
        self.assertEqual(ids.sync('map_a',g),{})
        self.assertEqual(set(ids.by_id),previous)
        removed=ids.sync('map_b',g)
        self.assertEqual(set(removed.values()),previous)
        self.assertFalse(previous.intersection(ids.by_id))
        ids.sync(None,g)
        self.assertFalse(ids.by_id)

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
