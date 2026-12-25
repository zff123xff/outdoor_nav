"""GPS task reference/launch regression tests runnable without a ROS installation."""
import ast
import math
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile, TemporaryDirectory
from types import SimpleNamespace as NS
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/external_pkg/multi_goal_to_gp_goal'))
sys.path.insert(0, str(ROOT / 'src/external_pkg/co_search/co_search_nav'))
from multi_goal_to_gp_goal.coordinates import enu_to_lla, lla_to_enu, origin_from_parameters
from multi_goal_to_gp_goal.georeference import transform_point
from co_search_nav.task_geometry import region_for_task, region_in_map


def source_functions(relative, names, namespace):
    """Evaluate actual pure source functions without importing ROS launch."""
    tree = ast.parse((ROOT / relative).read_text())
    nodes = [n for n in tree.body if
             isinstance(n, ast.FunctionDef) and n.name in names or
             isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and
                 t.id in names for t in n.targets)]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), relative, 'exec'), namespace)
    return namespace


class LaunchValue:
    def __init__(self, value):
        self.value = value

    def perform(self, context):
        return self.value


class GpsTaskReferenceTest(unittest.TestCase):
    origin = (30.813, 120.834, 9.0)

    def test_reference_contract_rejects_wrong_frame_and_invalid_values(self):
        values = [NS(type=3, double_value=v) for v in self.origin]
        frame = NS(type=4, string_value='robot_1/odom')
        self.assertEqual(origin_from_parameters(values + [frame], 'robot_1/odom'), self.origin)
        with self.assertRaisesRegex(ValueError, 'expected robot_1/map, got robot_1/odom'):
            origin_from_parameters(values + [frame], 'robot_1/map')
        for bad in (values, [NS(type=2)] + values[1:] + [frame],
                    [NS(type=3, double_value=91.)] + values[1:] + [frame],
                    values[:2] + [NS(type=3, double_value=math.nan), frame],
                    [NS(type=3, double_value=0.)]*2 + values[2:] + [frame]):
            with self.assertRaises(ValueError):
                origin_from_parameters(bad, 'robot_1/odom')

    def test_bringup_keeps_projection_frame_instead_of_planner_frame(self):
        nav2 = 'src/robot_launch/robot_launch/bringup/nav2.py'
        funcs = source_functions(nav2, {'FRAME_PARAM_NAMES', '_rewrite_param_value',
            '_rewrite_params_values', '_rewrite_params_with_namespace', '_flatten_node_selectors'},
            dict(yaml=yaml, NamedTemporaryFile=NamedTemporaryFile,
                 LaunchConfiguration=lambda _: LaunchValue('false')))
        config = source_functions(
            'src/external_pkg/multi_goal_to_gp_goal/multi_goal_to_gp_goal/navigation_client.py',
            {'navigation_parameters'}, dict(yaml=yaml))
        with TemporaryDirectory() as directory:
            path = Path(directory)/'params.yaml'
            for configured, expected in ((None, 'map'), ('map', 'map'), ('odom', 'odom'),
                                         ('robot_1/odom', 'odom')):
                bridge = dict(zip(('reference_latitude', 'reference_longitude',
                                   'reference_altitude'), self.origin))
                if configured is not None:
                    bridge['goal_output_frame'] = configured
                path.write_text(yaml.safe_dump({
                    'nav2_input_bridge': {'ros__parameters': bridge},
                    'straight_planner': {'ros__parameters': {'global_frame': 'map'}}}))
                rewritten = Path(funcs['_rewrite_params_with_namespace'](
                    None, LaunchValue(str(path)), LaunchValue('robot_1')))
                try:
                    active = yaml.safe_load(rewritten.read_text())
                    actual = active['/robot_1/nav2_input_bridge']['ros__parameters']
                    self.assertEqual(actual['goal_output_frame'], 'robot_1/'+expected)
                    task_frame = config['navigation_parameters'](path)['global_frame']
                    self.assertEqual(task_frame.removeprefix('robot_1/'), expected)
                    self.assertEqual(active['/robot_1/straight_planner']['ros__parameters']['global_frame'],
                                     'robot_1/map')
                finally:
                    rewritten.unlink()
        # The Node override is later than the YAML file and must not undo it.
        tree = ast.parse((ROOT / nav2).read_text())
        node = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == 'input_bridge_node' for t in n.targets))
        self.assertFalse(any(isinstance(n, ast.Constant) and n.value == 'goal_output_frame'
                             for n in ast.walk(node)))

    def test_gps_region_rotates_center_and_direction_exactly_once(self):
        transform = (17., -12., 3., math.radians(73.))
        center = (5., -7., 1.)
        lat, lon, alt = enu_to_lla(*center, *self.origin)
        task = dict(coordinate_mode='gps', center_gps=dict(latitude=lat, longitude=lon, altitude=alt),
                    rectangle=dict(length_m=12., width_m=6., yaw_deg=30.))
        region = region_for_task(task, self.origin)
        mapped = region_in_map(region, transform)
        expected = transform_point(transform, center)
        self.assertLess(math.dist((mapped.center_x, mapped.center_y), expected[:2]), 1e-5)
        self.assertAlmostEqual(mapped.yaw, math.radians(103.))
        # Every corner follows the same authoritative TF used by point goals.
        for x, y in ((6., 3.), (6., -3.), (-6., -3.), (-6., 3.)):
            enu_xy = region.to_world(x, y)
            self.assertLess(math.dist(mapped.to_world(x,y), transform_point(transform, (*enu_xy, 0.))[:2]), 1e-8)
        self.assertLess(math.dist(lla_to_enu(lat, lon, alt, *self.origin), center), 1e-5)

if __name__ == '__main__':
    unittest.main()
