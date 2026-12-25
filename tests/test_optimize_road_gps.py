"""Offline optimizer and runtime GPS-road compatibility regressions."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/optimize_road_gps.py'
spec = importlib.util.spec_from_file_location('optimize_road_gps', SCRIPT)
opt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(opt)


class OptimizeRoadGpsTest(unittest.TestCase):
    def fixture(self, yaw=73., noise=None):
        origin = (30.8135729, 120.8344527, 9.667596)
        points = [(12., -8., 2.), (42., -4., 2.5), (15., 32., 3.),
                  (47., 38., 4.), (-18., 18., 1.5), (5., -31., 1.)]
        ids = [7, 3, 12, 9, 1, 4]
        header = 'map:\n0 default\nlla_mode:\n0\nnode:\n'
        nodes = ''.join(f'{i} 0 0 {x} {y} {z} nan nan nan\n'
                        for i, (x,y,z) in zip(ids, points))
        graph = header + nodes + 'edge:\n0 0 0 7 3 0\n\ngps_reference:\n'
        for j, (i,p) in enumerate(zip(ids, points)):
            delta = tuple(a-b for a,b in zip(p, points[0]))
            east, north = opt.rotate(delta, math.radians(yaw))
            de,dn,du = noise[j] if noise else (0.,0.,0.)
            fix = opt.enu_to_lla(east+de, north+dn, delta[2]+du, *origin)
            graph += f'{i} {fix[0]} {fix[1]} {fix[2]}\n'
        return graph, origin

    def test_exact_positive_negative_yaw_and_nonzero_first_map(self):
        for yaw in (73., -120.):
            raw, origin = self.fixture(yaw)
            output, report = opt.optimize_document(raw, '.yaml')
            self.assertEqual(raw.split('gps_reference:')[0], output.split('gps_reference:')[0])
            self.assertEqual(report['first_node_id'], 7)
            self.assertAlmostEqual(report['optimized_yaw_deg'], yaw, places=5)
            self.assertEqual(report['map_from_enu'][:3], (12., -8., 2.))
            self.assertLess(math.dist(opt.lla_to_enu(*report['optimized_origin_lla'], *origin), (0,0,0)), .001)
            self.assertLess(report['optimized_reference_consistency']['horizontal_max_m'], .001)
            self.assertEqual(report['scale'], 1.)

    def test_robust_first_anchor_outlier_and_independent_height(self):
        noise = [(8., -7., 10.), (.1, -.1, .1), (-.1,.05,-.1),
                 (.05,.1,.0), (-.05,-.08,.1), (.02,.03,-.1)]
        raw, origin = self.fixture(noise=noise)
        output, report = opt.optimize_document(raw, '.yaml')
        self.assertLess(math.dist(opt.lla_to_enu(*report['optimized_origin_lla'], *origin), (0,0,0)), .6)
        self.assertLess(abs(report['optimized_yaw_deg']-73.), .7)
        self.assertTrue(report['references'][0]['horizontal_outlier'])
        self.assertTrue(report['references'][0]['vertical_outlier'])
        self.assertEqual(report['horizontal_inlier_count'], 5)
        self.assertLess(report['optimized_observation_fit']['horizontal_rms_m'],
                        report['original_observation_fit']['horizontal_rms_m'])
        self.assertLess(opt.road_reference_frame(output)['max_error'], .001)
        # Alter only altitude: horizontal estimate must remain unchanged.
        raw2, _ = self.fixture(noise=[(a,b,c+30.) for a,b,c in noise])
        _, report2 = opt.optimize_document(raw2, '.yaml')
        self.assertAlmostEqual(report['optimized_yaw_deg'], report2['optimized_yaw_deg'], places=8)
        self.assertAlmostEqual(report2['optimized_origin_lla'][2]-report['optimized_origin_lla'][2], 30., places=5)

    def test_json_preserves_metadata_and_legacy_ids(self):
        raw, _ = self.fixture()
        doc = opt.parse_net(raw).to_json('robot_1/map')
        doc['custom'] = {'note': 'keep'}
        doc['nodes'][0]['id'] = 'legacy'
        doc['edges'][0]['from'] = 'legacy'
        doc['net_meta']['gps_reference'][0][0] = 'legacy'
        original = copy.deepcopy(doc)
        output, report = opt.optimize_document(json.dumps(doc), '.json')
        result = json.loads(output)
        self.assertEqual(result['net_meta']['gps_reference'][0][0], 'legacy')
        result['net_meta']['gps_reference'] = original['net_meta']['gps_reference']
        self.assertEqual(result, original)
        self.assertEqual(report['reference_count'], 6)

    def test_bad_input(self):
        raw, _ = self.fixture()
        with self.assertRaises(ValueError):
            opt.optimize_document(raw.rsplit('\n', 5)[0]+'\n', '.yaml')
        with self.assertRaises(ValueError):
            opt.optimize_document(raw, '.yaml', min_baseline=1000.)
        with self.assertRaises(ValueError):
            opt.optimize_document(raw+'99 30 120 0\n', '.yaml')
        with self.assertRaises(ValueError):
            opt.optimize_document(raw+'7 30 120 0\n', '.yaml')
        graph = opt.parse_net(raw)
        for row in graph.nodes.values():
            row[3:5] = ['0', '0']
        with self.assertRaises(ValueError):
            opt.optimize(graph)

    def test_cli_default_output_no_overwrite(self):
        raw, _ = self.fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'net.yaml'
            path.write_text(raw)
            command = [sys.executable, str(SCRIPT), '--input', str(path)]
            proc = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            graph = path.with_name('net_optimized.yaml')
            report = path.with_name('net_optimized_report.json')
            first_output = graph.read_bytes()
            self.assertEqual(path.read_text(), raw)
            self.assertEqual(json.loads(report.read_text())['first_node_id'], 7)
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertEqual(graph.read_bytes(), first_output)
            self.assertNotEqual(subprocess.run(command+['--output', str(path)],
                                              capture_output=True).returncode, 0)
            self.assertEqual(path.read_text(), raw)


if __name__ == '__main__':
    unittest.main()
