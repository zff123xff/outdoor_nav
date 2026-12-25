"""Manual GPS-road service launch validation without ROS/hardware/systemd."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/external_pkg/multi_goal_to_gp_goal'))
spec = importlib.util.spec_from_file_location('gps_road_service', ROOT / 'deploy/nx/autostart/start_gps_road.py')
service = importlib.util.module_from_spec(spec)
spec.loader.exec_module(service)


class RoadServiceTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.map = self.root / 'route'
        self.map.mkdir()
        (self.map / 'optimized_map.pcd').write_bytes(b'PCD placeholder')
        self.graph = self.map / 'net.yaml'
        self.graph.write_text('map:\n0 default\nlla_mode:\n0\nnode:\n'
                              '0 0 0 0 0 0 nan nan nan\n1 0 0 10 0 0 nan nan nan\n'
                              'edge:\n0 0 0 0 1 0\n'
                              'gps_reference:\n0 30 120 8\n1 30 120.0001 8\n')
        self.env = dict(GPS_ROAD_MAP_DIRECTORY='route')

    def tearDown(self):
        self.tmp.cleanup()

    def test_default_manual_navigation_command(self):
        ns, cloud, wait, cmd, fit = service.configuration(self.root, self.env)
        self.assertEqual(ns, 'robot_1')
        self.assertTrue(cloud)
        self.assertEqual(wait, 30)
        for arg in ('nav_mode:=gps_navigation', 'global_planner_mode:=road', 'navigation_only:=true',
                    'use_auto_origin:=true', 'map_source:=pcd', 'mqtt:=false',
                    'map_path:=' + str(self.map / 'optimized_map.pcd')):
            self.assertIn(arg, cmd)
        self.assertEqual(fit['origin'], (30., 120., 8.))
        self.assertFalse(any('enable_lio_velocity_aiding' in v for v in cmd))

    def test_fcu_deskew_custom_pcd_and_params(self):
        (self.map / 'custom.pcd').write_bytes(b'pcd')
        (self.root / 'nav.yaml').write_text('config')
        _, cloud, _, cmd, _ = service.configuration(self.root, dict(self.env,
            GPS_ROAD_MAP_PATH='custom.pcd', GPS_ROAD_USE_GPS_LIO_CLOUD='false',
            GPS_ROAD_PARAMS_FILE='nav.yaml'))
        self.assertFalse(cloud)
        self.assertIn('use_gps_lio_cloud:=false', cmd)
        self.assertIn('map_path:=' + str(self.map / 'custom.pcd'), cmd)
        self.assertIn('params_file:=' + str(self.root / 'nav.yaml'), cmd)

    def test_missing_directory_bad_refs_and_external_pcd(self):
        with self.assertRaises(ValueError):
            service.configuration(self.root, {})
        (self.root / 'elsewhere.pcd').write_bytes(b'pcd')
        with self.assertRaises(ValueError):
            service.configuration(self.root, dict(self.env, GPS_ROAD_MAP_PATH='../elsewhere.pcd'))
        self.graph.write_text(self.graph.read_text().replace('1 30 120.0001 8\n', ''))
        with self.assertRaises(ValueError):
            service.configuration(self.root, self.env)

    def test_lock_prevents_operator_or_second_service(self):
        fd = service.acquire_ownership(self.root, 'robot_1')
        try:
            with self.assertRaisesRegex(RuntimeError, 'already owns'):
                service.acquire_ownership(self.root, 'robot_1')
        finally:
            os.close(fd)
        os.close(service.acquire_ownership(self.root, 'robot_1'))

    def test_graph_readiness_aux_and_duplicate(self):
        node = Mock()
        node.get_node_names_and_namespaces.return_value = [('go2w_driver','/robot_1')]
        node.count_publishers.side_effect = lambda topic: int(not topic.endswith('/cloud_registered_body'))
        self.assertEqual(service.graph_status(node, 'robot_1', False), [])
        self.assertIn('fast_lio_gps', service.graph_status(node, 'robot_1', True))
        node.get_node_names_and_namespaces.return_value += [('fast_lio_gps','/robot_1')]
        node.count_publishers.side_effect = None
        node.count_publishers.return_value = 1
        self.assertEqual(service.graph_status(node, 'robot_1', True), [])
        node.get_node_names_and_namespaces.return_value += [('planner_server','/robot_1')]
        with self.assertRaisesRegex(RuntimeError, 'Existing navigation nodes'):
            service.graph_status(node, 'robot_1', True)
        node.get_node_names_and_namespaces.return_value = [('go2w_driver','/robot_1')]
        node.count_publishers.return_value = 2
        with self.assertRaisesRegex(RuntimeError, 'Duplicate hardware'):
            service.graph_status(node, 'robot_1', False)

    def test_external_navigation_is_refused_not_killed(self):
        with patch.object(service, 'matches', return_value=[(123, '99', 'planner_server')]):
            with self.assertRaisesRegex(RuntimeError, 'stop them first'):
                service.reject_external(self.root, 'robot_1')

    def test_install_only(self):
        base = ROOT / 'deploy/nx/autostart'
        installer = (base / 'install-gps-road.sh').read_text()
        self.assertIn('systemctl daemon-reload', installer)
        for invocation in ('systemctl enable ', 'systemctl start ', 'systemctl restart '):
            self.assertNotIn(invocation, installer)
        unit = (base / 'outdoor-gps-road.service').read_text()
        self.assertIn('Restart=no', unit)
        self.assertIn('BindsTo=outdoor-real.service', unit)
        self.assertIn('KillSignal=SIGINT', unit)


if __name__ == '__main__':
    unittest.main()
