"""Exercise the manager's stop state machine without starting ROS or hardware."""
import ast
import signal
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock


SOURCE = Path(__file__).resolve().parents[1] / 'scripts' / 'robot_manager.py'
NAMES = {'begin_stop', 'finish_localization_clear', 'request_stop_stack',
         'check_localization_clear_timeout'}
CLOCK = SimpleNamespace(now=10.0)
CLOCK.monotonic = lambda: CLOCK.now
tree = ast.parse(SOURCE.read_text())
manager = next(node for node in tree.body if isinstance(node, ast.ClassDef)
               and node.name == 'Manager')
methods = [node for node in manager.body if isinstance(node, ast.FunctionDef)
           and node.name in NAMES]
namespace = {'signal': signal, 'time': CLOCK, 'Trigger': SimpleNamespace(Request=object)}
exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), 'exec'), namespace)
StopMachine = type('StopMachine', (), {name: namespace[name] for name in NAMES})


class Future:
    def __init__(self):
        self.finished = False
        self.callback = None
        self.value = None

    def add_done_callback(self, cb):
        self.callback = cb

    def done(self):
        return self.finished

    def cancel(self):
        self.finished = True
        self.callback(self)

    def result(self):
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def reply(self, success=True, error=None):
        self.finished = True
        self.value = error if error is not None else SimpleNamespace(success=success, message='test')
        self.callback(self)


class StopTest(unittest.TestCase):
    def setUp(self):
        CLOCK.now = 10.0
        self.manager = m = StopMachine()
        m.proc = Mock()
        m.mode, m.source = 'network_nav', 'pcd'
        m.stopping_at = m.localization_clear_deadline = m.localization_clear_future = None
        m.ready = True
        m.stop_requested = False
        m.backend_state = 'localization_committed'
        m.task_message = ''
        m.get_logger = Mock()
        m.clear_localization_client = Mock()
        m.clear_localization_client.service_is_ready.return_value = True
        self.future = Future()
        m.clear_localization_client.call_async.return_value = self.future

    def assert_stopped(self):
        m = self.manager
        m.proc.send.assert_called_once_with(signal.SIGINT)
        self.assertFalse(m.ready)
        self.assertFalse(m.stop_requested)
        self.assertIsNone(m.localization_clear_future)
        self.assertIsNone(m.localization_clear_deadline)

    def test_success(self):
        m = self.manager
        m.request_stop_stack()
        self.assertTrue(m.stop_requested)
        self.assertFalse(m.ready)
        m.proc.send.assert_not_called()
        m.request_stop_stack()
        m.clear_localization_client.call_async.assert_called_once()
        self.future.reply()
        self.assert_stopped()
        self.assertEqual(m.backend_state, 'localization_cleared')

    def test_unavailable(self):
        m = self.manager
        m.clear_localization_client.service_is_ready.return_value = False
        m.request_stop_stack()
        self.assert_stopped()
        m.get_logger().warning.assert_called_once()

    def test_request_error(self):
        m = self.manager
        m.clear_localization_client.call_async.side_effect = RuntimeError('send')
        m.request_stop_stack()
        self.assert_stopped()

    def test_negative_response(self):
        self.manager.request_stop_stack()
        self.future.reply(success=False)
        self.assert_stopped()

    def test_response_error(self):
        self.manager.request_stop_stack()
        self.future.reply(error=RuntimeError('response'))
        self.assert_stopped()

    def test_timeout_late_response(self):
        m = self.manager
        m.request_stop_stack()
        CLOCK.now = 11.9
        m.check_localization_clear_timeout()
        m.proc.send.assert_not_called()
        CLOCK.now = 12.0
        m.check_localization_clear_timeout()
        self.assert_stopped()
        # Even if the server responds late, a newer launch cannot be stopped.
        m.proc = Mock()
        m.stopping_at = None
        self.future.reply()
        m.proc.send.assert_not_called()

    def test_non_pcd_mode(self):
        m = self.manager
        m.mode, m.source = 'gps_navigation', ''
        m.request_stop_stack()
        self.assert_stopped()
        m.clear_localization_client.call_async.assert_not_called()


if __name__ == '__main__':
    unittest.main()
