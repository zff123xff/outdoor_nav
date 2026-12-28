"""Exercise the actual session profile and tick methods without ROS hardware."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

SOURCE = (Path(__file__).resolve().parents[1] /
          'src/robot_launch/robot_launch/continuous_localization.py')
tree = ast.parse(SOURCE.read_text())
node = next(n for n in tree.body if isinstance(n, ast.ClassDef)
            and n.name == 'ContinuousLocalization')
method_names = {'tick', 'parameter_target', 'reset_lease_admission', 'on_initial'}
constants = [n for n in tree.body if isinstance(n, ast.Assign)
             and any(isinstance(t, ast.Name) and t.id.startswith('EV_') for t in n.targets)]
methods = [n for n in node.body if isinstance(n, ast.FunctionDef) and n.name in method_names]
ns = {'math': math, 'time': SimpleNamespace(monotonic=lambda: 10.),
      'Int32': SimpleNamespace, 'String': SimpleNamespace}
exec(compile(ast.Module(body=constants+methods, type_ignores=[]), str(SOURCE), 'exec'), ns)


class Session:
    tick = ns['tick']
    parameter_target = ns['parameter_target']
    reset_lease_admission = ns['reset_lease_admission']
    on_initial = ns['on_initial']

    def __init__(self):
        self.state = SimpleNamespace(connected=True, armed=False)
        self.state_at = self.origin_at = self.raw_at = self.preview_at = 10.
        self.estimator_at = self.lio_at = 10.
        self.estimator = SimpleNamespace(attitude_status_flag=True,
                                         velocity_horiz_status_flag=True,
                                         pos_horiz_abs_status_flag=True)
        self.origin_ok = True
        self.blocked = self.ever_ready = False
        self.correction = object()
        self.correction_until = 0
        self.velocity_configured = True
        self.have_initial = True
        self.wait_initial_since = None
        self.preview = object()
        self.preview_stamp = 99
        self.lease_started_ns = None
        self.lease_has_preview = False
        self.heading_limit_deg = 20.
        self.position_profile = 13
        self.original = (4, 13)
        self.allow_writes = self.gps = True
        self.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=100))
        self.count_publishers = lambda _: 1
        self.configure = Mock(return_value=True)
        self.publish_lease = Mock()
        self.position_delta_xy = lambda: .03
        self.heading_error = Mock(return_value=58.)
        self.jump_recovery = SimpleNamespace(active=False)
        self.health_pub = Mock()
        self.status_pub = Mock()
        self.log_fusion_status = Mock()

    def status(self):
        return self.status_pub.publish.call_args.args[0].data


class TestContinuousLocalizationProfiles(unittest.TestCase):
    def setUp(self):
        self.s = Session()

    def test_no_yaw_profile_before_new_preview(self):
        self.s.tick()
        self.s.configure.assert_called_with(4)
        self.assertEqual(self.s.status(), 'WAIT_POSITION_PREVIEW')
        self.assertFalse(self.s.ready)
        self.s.preview_stamp = 101
        self.s.tick()
        self.s.configure.assert_called_with(13)
        self.assertEqual(self.s.status(), 'WAIT_FCU_HEADING')
        self.assertFalse(self.s.ready)

    def test_configured_profile_and_heading_required(self):
        self.s.tick()
        self.s.preview_stamp = 101
        self.s.configure.return_value = False
        self.s.tick()
        self.assertEqual(self.s.status(), 'FCU_CONFIGURING_POSITION')
        self.assertFalse(self.s.ready)
        self.s.configure.return_value = True
        self.s.heading_error.return_value = 3.
        self.s.tick()
        self.assertEqual(self.s.status(), 'NAV_READY')
        self.assertTrue(self.s.ready)

    def test_initial_pose_clears_admission_and_returns_to_velocity(self):
        self.s.tick()
        self.s.preview_stamp = 101
        self.s.tick()
        self.s.on_initial(None)
        self.assertFalse(self.s.lease_has_preview)
        self.s.tick()
        self.s.configure.assert_called_with(4)
        self.assertEqual(self.s.status(), 'WAIT_INITIAL_POSE')
        self.assertFalse(self.s.ready)

    def test_expired_correction_returns_to_velocity(self):
        self.s.tick()
        self.s.preview_stamp = 101
        self.s.tick()
        self.s.correction_until = 99
        self.s.tick()
        self.s.configure.assert_called_with(4)
        self.assertFalse(self.s.lease_has_preview)
        self.assertFalse(self.s.ready)

    def test_yaw_opt_out_and_gps_policy(self):
        self.s.position_profile = 5
        self.s.tick()
        self.s.preview_stamp = 101
        self.s.tick()
        self.s.configure.assert_called_with(5)
        self.assertEqual(self.s.parameter_target(5), (5, 13))
        self.s.gps = False
        self.assertEqual(self.s.parameter_target(13), (13, 0))

    def test_read_only_profile_compatibility(self):
        self.s.allow_writes = False
        self.s.original = (13, 13)
        self.assertEqual(self.s.parameter_target(4), (13, 13))
        self.assertEqual(self.s.parameter_target(13), (13, 13))
        self.s.original = (5, 13)
        self.assertEqual(self.s.parameter_target(4), (5, 13))
        self.assertEqual(self.s.parameter_target(13), (13, 13))


if __name__ == '__main__':
    unittest.main()
