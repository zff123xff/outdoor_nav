"""GPS road alignment preserves map coordinates and the first geographic origin."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/external_pkg/multi_goal_to_gp_goal'))
from multi_goal_to_gp_goal.coordinates import enu_to_lla, lla_to_enu
from multi_goal_to_gp_goal.georeference import road_reference_frame, transform_point


class GpsRoadReferenceTest(unittest.TestCase):
    def graph(self, yaw, count=3):
        origin = (30.81, 120.83, 10.)
        a = math.radians(yaw)
        c, s = math.cos(a), math.sin(a)
        points = [(12., -8., 2.), (40., 16., 2.), (15., 32., 2.)][:count]
        fixes = [enu_to_lla(c*(x-12)-s*(y+8), s*(x-12)+c*(y+8), z-2., *origin)
                 for x, y, z in points]
        text = 'map:\n0 default\nlla_mode:\n0\nnode:\n'
        text += ''.join(f'{i} 0 0 {x} {y} {z} nan nan nan\n' for i, (x,y,z) in enumerate(points))
        text += 'edge:\ngps_reference:\n'
        text += ''.join(f'{i} {lat} {lon} {alt}\n' for i, (lat,lon,alt) in enumerate(fixes))
        return text, points, fixes

    def test_first_reference_and_inverse(self):
        for count in (2, 3):
            for heading in (-120., 73.):
                text, points, fixes = self.graph(heading, count)
                result = road_reference_frame(text)
                self.assertEqual(result['origin'], fixes[0])
                self.assertAlmostEqual(result['yaw_deg'], heading, places=5)
                x, y, z, a = result['map_from_enu']
                for point, fix in zip(points, fixes):
                    e,n,u = lla_to_enu(*fix, *result['origin'])
                    actual = (x+math.cos(a)*e-math.sin(a)*n,
                              y+math.sin(a)*e+math.cos(a)*n, z+u)
                    self.assertLess(math.dist(point, actual), 1e-5)

    def test_noisy_reference_keeps_first_node_exact(self):
        text, points, fixes = self.graph(73.)
        bad_fix = enu_to_lla(2., 1., .25, *fixes[2])
        text = text.replace('2 ' + ' '.join(map(str, fixes[2])),
                            '2 ' + ' '.join(map(str, bad_fix)))
        result = road_reference_frame(text)
        self.assertEqual(result['first_node_id'], 0)
        self.assertEqual(transform_point(result['map_from_enu'], (0., 0., 0.)), points[0])
        self.assertGreater(result['rms'], .1)
        x, y, z, yaw = result['map_from_enu']
        # A display-frame road pick converts back to the original map coordinates.
        demo = (4., -3., .5)
        mx, my, mz = transform_point(result['map_from_enu'], demo)
        c, s = math.cos(yaw), math.sin(yaw)
        self.assertAlmostEqual(c*(mx-x)+s*(my-y), demo[0])
        self.assertAlmostEqual(-s*(mx-x)+c*(my-y), demo[1])
        self.assertAlmostEqual(mz-z, demo[2])

    def test_invalid_references(self):
        text, _, _ = self.graph(73., 1)
        with self.assertRaises(ValueError):
            road_reference_frame(text)
        text, _, _ = self.graph(73.)
        with self.assertRaises(ValueError):
            road_reference_frame(text + '0 30.81 120.83 10\n')
        with self.assertRaises(ValueError):
            road_reference_frame(text + '99 30.81 120.83 10\n')


if __name__ == '__main__':
    unittest.main()
