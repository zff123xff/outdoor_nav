import tempfile
import unittest
from pathlib import Path
from robot_manager.contracts import encode_pgm, occupancy_from_pgm, parse_pgm, pgm_from_occupancy, resolve_project_path, validate_road_graph

class ContractTests(unittest.TestCase):
    def test_project_path_rejects_escape(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError): resolve_project_path(directory, '../outside')
    def test_project_path_accepts_child(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); (root/'maps').mkdir()
            self.assertEqual(resolve_project_path(root,'maps',must_exist=True),root/'maps')
    def test_pgm_round_trip_and_grid_orientation(self):
        pixels=[255,0,127,255]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'map.pgm'; path.write_bytes(encode_pgm(2,2,255,pixels))
            width,height,maxval,parsed=parse_pgm(path)
        self.assertEqual((width,height,maxval),(2,2,255)); self.assertEqual(parsed,pixels)
        occupancy=occupancy_from_pgm(2,2,parsed,maxval,0,0.65,0.196)
        self.assertEqual(occupancy,[-1,0,0,100]); self.assertEqual(pgm_from_occupancy(2,2,occupancy),pixels)
    def test_road_graph_validates_edge_endpoints(self):
        graph={'version':1,'frame_id':'robot_1/map','nodes':[{'id':'a','x':0,'y':0},{'id':'b','x':1,'y':1}],
               'edges':[{'id':'e','from':'a','to':'b','width_m':1.0}]}
        self.assertEqual(len(validate_road_graph(graph)['edges']),1)
        graph['edges'][0]['to']='missing'
        with self.assertRaises(ValueError): validate_road_graph(graph)

if __name__=='__main__': unittest.main()
