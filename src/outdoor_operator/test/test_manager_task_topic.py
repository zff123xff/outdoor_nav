"""Test Operator Task topic submission, tracking, and cancellation without ROS."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import TestCase, main
from unittest.mock import Mock

SOURCE = Path(__file__).resolve().parents[1] / 'scripts' / 'robot_manager.py'
NAMES = {'request_gps_task', 'gps_topic_ready', 'on_gps_task_status', 'on_gps_task_event', 'cancel'}
tree = ast.parse(SOURCE.read_text())
manager = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Manager')
methods = [n for n in manager.body if isinstance(n, ast.FunctionDef) and n.name in NAMES]
clock = NS(monotonic=lambda: 20.)
ns = dict(json=json, math=math, time=clock, Task=NS,
          GetParameters=NS(Request=NS), REFERENCE_NAMES=('lat','lon','alt'),
          coordinates=lambda *p: p, origin_from_parameters=lambda *a: (30.,120.,9.),
          lla_to_enu=lambda *a: (1.,2.,3.), BUSY={'checking','sending','active','canceling'})
exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), 'exec'), ns)
Manager = type('Manager', (), {name: ns[name] for name in NAMES})


class TaskTopicTest(TestCase):
    def setUp(self):
        n = self.n = Manager()
        n.require_control = n.require_running = n.require_idle = Mock()
        n.running = Mock(return_value=True)
        n.fresh_pose = Mock(return_value=True)
        n.stopping_at = None
        n.mode, n.frame = 'gps_navigation', 'robot_1/map'
        n.gps_param = Mock()
        n.gps_task_pub = Mock()
        n.gps_task_pub.get_subscription_count.return_value = 1
        n.gps_task_status, n.gps_task_status_at = NS(progress=0), 19.
        n.nav, n.follow = Mock(), Mock()
        n.gps_task_seq, n.gps_task_key, n.gps_task_deadline = 56, None, None
        n.finish = Mock()
        n.cancel_requested = False
        n._goal_handle = None

    def submit(self, kind, count):
        n = self.n
        result = n.request_gps_task(kind, [30.,120.,9.] * count)
        future = n.param_future
        future.add_done_callback.call_args.args[0](future)
        return result, n.gps_task_pub.publish.call_args.args[0]

    def event(self, event, task_id=141, seq=57, **extra):
        self.n.on_gps_task_event(NS(data=json.dumps(dict(
            event=event, task_id=str(task_id), mission_seq_id=seq, **extra))))

    def test_141_topic_submission_and_correlated_cancel(self):
        n = self.n
        result, task = self.submit('patrol_line', 2)
        self.assertEqual(result, {'task_id':'57'})
        self.assertEqual((task.task_id, task.mission_seq_id, len(task.waypoints)), (141,57,6))
        n.cancel()  # before acceptance: do not race the original publish
        self.assertEqual(n.gps_task_pub.publish.call_count, 1)
        self.event('accepted', seq=58)
        self.assertEqual(n.task_state, 'sending')
        self.event('accepted')
        self.assertEqual(n.task_state, 'canceling')
        cancel = n.gps_task_pub.publish.call_args.args[0]
        self.assertEqual((cancel.task_id, cancel.mission_seq_id, cancel.cancel), (141,57,True))
        self.event('rejected', cancel=True)
        n.finish.assert_not_called()
        self.event('failed', message='canceled: stopped')
        n.finish.assert_called_once_with('canceled', 'canceled: stopped')

    def test_141_requires_exactly_two_points(self):
        for count in (0,1,3):
            with self.assertRaises(ValueError):
                self.n.request_gps_task('patrol_line', [30.,120.,9.] * count)
        self.n.gps_task_pub.publish.assert_not_called()

    def test_status_and_success(self):
        n = self.n
        self.submit('single', 1)
        self.event('accepted', task_id=140)
        n.on_gps_task_status(NS(task_id='58', progress=22))
        self.assertEqual(n.progress, {})
        n.on_gps_task_status(NS(task_id='57', progress=42))
        self.assertEqual(n.progress['progress'], 42)
        self.event('completed', task_id=140, message='arrived')
        n.finish.assert_called_once_with('succeeded','arrived')

    def test_multi_point_id_and_busy_rejection(self):
        self.n.gps_task_status.progress = 1
        with self.assertRaises(ValueError):
            self.n.request_gps_task('multi_point', [30.,120.,9.] * 3)
        self.n.gps_task_status.progress = 0
        _, task = self.submit('multi_point', 3)
        self.assertEqual(task.task_id, 145)
        self.event('rejected', task_id=145, message='another task is still active')
        self.n.finish.assert_called_once_with('rejected','another task is still active')

if __name__ == '__main__':
    main()
