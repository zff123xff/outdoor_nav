"""Verify preview origin selection and map-frame pick conversion without ROS."""
import ast
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/external_pkg/multi_goal_to_gp_goal'))
from multi_goal_to_gp_goal.georeference import transform_point

source = ROOT / 'src/outdoor_operator/scripts/map_preview.py'
tree = ast.parse(source.read_text())
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MapPreview')
methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ('sync_anchor', 'to_map')]
scope = dict(transform_point=transform_point)
exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), scope)


class PreviewContract(unittest.TestCase):
    def test_preview_and_original_map_picks(self):
        import math
        p = SimpleNamespace(m=SimpleNamespace(frame='robot_1/map', running=lambda: False),
                            frame='robot_1/operator_preview', gps_reference_origin=True)
        p.publish_anchor = lambda transform: setattr(p, 'map_from_preview', transform)
        # LiDAR preview with no topology/reference stays at original map origin.
        scope['sync_anchor'](p)
        self.assertEqual(p.map_from_preview, (0., 0., 0., 0.))
        self.assertIsNone(p.gps_origin)
        graph = SimpleNamespace(gps_references={7: ['7', '30', '120', '8']},
                                nodes={7: ['7','0','0','12','-5','2','nan','nan','nan']})
        scope['sync_anchor'](p, graph)
        self.assertEqual(p.map_from_preview, (12., -5., 2., 0.))
        self.assertIsNone(p.gps_origin)
        alignment = dict(map_from_enu=(12., -5., 2., math.pi/2), origin=(30.,120.,8.))
        scope['sync_anchor'](p, graph, alignment)
        self.assertEqual(p.gps_origin, alignment['origin'])
        x,y,z,yaw = scope['to_map'](p, p.frame, 2., 0., 0., 0.)
        self.assertAlmostEqual(x,12.)
        self.assertAlmostEqual(y,-3.)
        self.assertEqual(z,2.)
        self.assertAlmostEqual(yaw,math.pi/2)
        self.assertEqual(scope['to_map'](p,p.m.frame,1.,2.,3.,.4), (1.,2.,3.,.4))
        p.gps_reference_origin = False
        scope['sync_anchor'](p, graph, alignment)
        self.assertEqual(p.map_from_preview,(0.,0.,0.,0.))
        self.assertIsNone(p.gps_origin)

    def test_active_alignment_is_not_replaced_by_draft(self):
        m = SimpleNamespace(frame='robot_1/map', running=lambda: True, source='gps_road',
                            workspace=ROOT, expected_map=ROOT/'map.pcd',
                            gps_road_alignment=dict(map_from_enu=(4.,5.,0.,.3), origin=(30.,120.,8.), first_node_id=2))
        p = SimpleNamespace(m=m, frame='robot_1/operator_preview', gps_reference_origin=True, file='map.pcd')
        p.publish_anchor = lambda transform: setattr(p, 'map_from_preview', transform)
        scope['sync_anchor'](p)
        self.assertEqual(p.map_from_preview, m.gps_road_alignment['map_from_enu'])
        self.assertEqual(p.gps_origin, m.gps_road_alignment['origin'])


if __name__ == '__main__':
    unittest.main()
