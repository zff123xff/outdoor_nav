"""GPS cloud selection and hardware LIO startup are separate responsibilities.

Exercise the pure router and actual Manager.start command prefix without ROS.
"""
import ast
from pathlib import Path
from types import SimpleNamespace
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/robot_launch'))
from robot_launch.bringup.real_modes import describe, resolve_options


class GpsLioLaunchSwitchTest(unittest.TestCase):
    def test_mode_defaults_and_legacy(self):
        self.assertEqual(resolve_options('gps_navigation', {})['use_gps_lio_cloud'], 'true')
        external = {'use_mid360': 'false'}  # old harmless flag migrates
        self.assertEqual(resolve_options('gps_navigation', external)['use_gps_lio_cloud'], 'true')
        self.assertEqual(resolve_options('gps_navigation', {**external, 'use_sim_time': 'true'})['use_gps_lio_cloud'], 'false')
        for mode in ('network_nav', 'lidar_mapping'):
            self.assertEqual(resolve_options(mode, external)['use_gps_lio_cloud'], 'false')
            with self.assertRaises(ValueError):
                resolve_options(mode, {'use_gps_lio_cloud': 'true'})
        for name in ('use_go2w_driver', 'use_mid360', 'use_mavros', 'use_foxglove'):
            for mode in ('gps_navigation', 'lidar_mapping', 'network_nav'):
                with self.subTest(mode=mode, switch=name), self.assertRaises(ValueError):
                    resolve_options(mode, {name: 'true'})
                self.assertNotIn(name, resolve_options(mode, {name: 'false'}))
        with self.assertRaisesRegex(ValueError, 'hardware.launch.py'):
            resolve_options('gps_navigation', {'enable_lio_velocity_aiding': 'false'})
        with self.assertRaises(ValueError):
            resolve_options('gps_navigation', {'use_gps_lio_cloud': 'true', 'use_sim_time': 'true'})

    def test_description_matches_cloud_choice(self):
        for value in ('true', 'false'):
            text = describe('gps_navigation', {'use_gps_lio_cloud': value})
            if value == 'true':
                self.assertIn('[selected] [existing] GPS auxiliary cloud (fast_lio_gps)', text)
                self.assertIn('[disabled] [existing] lidar_deskew', text)
            else:
                self.assertIn('[disabled] [existing] GPS auxiliary cloud (fast_lio_gps)', text)
                self.assertIn('[selected] [existing] lidar_deskew', text)

    def test_shell_rejects_misplaced_switches_before_hardware_access(self):
        for args, expected in (
            (['--full-stack'], 'removed'),
            (['use_gps_lio_cloud:=false'], 'Navigation-only'),
        ):
            result = subprocess.run(['bash', str(ROOT/'launch_real.sh'), *args],
                                    capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 2)
            self.assertIn(expected, result.stderr)

    def test_manager_passes_both_values_for_gps_only(self):
        # Execute the real method up to the end of the GPS-specific command
        # construction, then return instead of touching files/starting ROS.
        path = ROOT/'src/outdoor_operator/scripts/robot_manager.py'
        tree = ast.parse(path.read_text())
        manager = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Manager')
        start = next(n for n in manager.body if isinstance(n, ast.FunctionDef) and n.name == 'start')
        stop = next(i for i, n in enumerate(start.body)
                    if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
                    and n.targets[0].id == 'configured')
        start.body = start.body[:stop] + [ast.Return(ast.Name(id='cmd', ctx=ast.Load()))]
        scope = dict(MODES={'gps_navigation', 'network_nav', 'lidar_mapping'}, matches=lambda *_: False,
                     require_navigation_only_entry=lambda: None)
        exec(compile(ast.fix_missing_locations(ast.Module(body=[start], type_ignores=[])),
                     str(path), 'exec'), scope)

        def command(mode, selected, aux_present=True):
            ns = 'robot_1'
            nodes = [('go2w_driver', '/robot_1')]
            if aux_present:
                nodes.append(('fast_lio_gps', '/robot_1'))
            # Deliberately no velocity bridge: consuming cloud does not
            # require PX4 velocity aiding to be active or even running.
            instance = SimpleNamespace(
                ns=ns, proc=None, workspace=ROOT, require_control=lambda: None,
                require_idle=lambda: None, external_navigation=lambda: False,
                get_node_names_and_namespaces=lambda: nodes,
                count_publishers=lambda topic: int(aux_present) if '/gps_lio/' in topic else 1,
                get_parameter=lambda key: SimpleNamespace(value={'use_gps_lio_cloud': selected}[key]))
            return scope['start'](instance, {'mode': mode})

        self.assertIn('use_gps_lio_cloud:=true', command('gps_navigation', True))
        self.assertIn('use_gps_lio_cloud:=false', command('gps_navigation', False, False))
        with self.assertRaisesRegex(ValueError, 'hardware auxiliary'):
            command('gps_navigation', True, False)
        for mode in ('network_nav', 'lidar_mapping'):
            args = command(mode, True, False)
            self.assertFalse(any('use_gps_lio_cloud' in x or 'enable_lio_velocity_aiding' in x for x in args))
        args = command('gps_navigation', True)
        self.assertIn('navigation_only:=true', args)
        self.assertFalse(any(x.split(':=')[0] in
                             ('use_go2w_driver','use_mid360','use_mavros','use_foxglove',
                              'enable_lio_velocity_aiding') for x in args))

    def test_mixed_install_is_rejected(self):
        path = ROOT/'src/outdoor_operator/scripts/robot_manager.py'
        tree = ast.parse(path.read_text())
        guard = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                     and n.name == 'require_navigation_only_entry')
        with tempfile.TemporaryDirectory() as tmp:
            scope = dict(ast=ast, Path=Path, get_package_share_directory=lambda _: tmp)
            exec(compile(ast.Module(body=[guard], type_ignores=[]), str(path), 'exec'), scope)
            entry = Path(tmp)/'launch'/'real.launch.py'
            entry.parent.mkdir()
            entry.write_text("DeclareLaunchArgument('use_mid360', default_value='true')")
            with self.assertRaisesRegex(ValueError, 'rebuild robot_launch and outdoor_operator'):
                scope['require_navigation_only_entry']()
            entry.write_text((ROOT/'src/robot_launch/launch/real.launch.py').read_text())
            scope['require_navigation_only_entry']()

    def test_real_modes_cannot_start_hardware_or_foxglove(self):
        source = ROOT / 'src/robot_launch/robot_launch/bringup'
        for name in ('point_goal.py', 'lidar_mapping.py', 'network_nav.py'):
            code = (source/name).read_text()
            self.assertNotIn('go2w_driver()', code)
            self.assertNotIn('use_mid360', code)
            self.assertNotIn('mavros.generate_launch_description', code)
            tree = ast.parse(code)
            foxglove_values = [v for n in ast.walk(tree) if isinstance(n, ast.Dict)
                              for k, v in zip(n.keys, n.values)
                              if isinstance(k, ast.Constant) and k.value == 'use_foxglove']
            self.assertEqual(len(foxglove_values), 1)
            self.assertEqual(ast.literal_eval(foxglove_values[0]), 'false')
        self.assertNotIn('livox_ros_driver2_node', (source/'nav2.py').read_text())


if __name__ == '__main__':
    unittest.main()
