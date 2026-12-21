"""Linux process-group regression tests; no ROS or hardware required."""
import ast
import ctypes
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from owned_launch import OwnedLaunch


def until(predicate, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('Timed out waiting for process state')


class OwnedLaunchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        # Adopt orphaned test grandchildren so test runners with a non-reaping
        # PID 1 do not accumulate zombies. Production does not use subreaping.
        libc = ctypes.CDLL(None, use_errno=True)
        old = ctypes.c_int()
        self.assertEqual(libc.prctl(37, ctypes.byref(old), 0, 0, 0), 0)
        self.assertEqual(libc.prctl(36, 1, 0, 0, 0), 0)
        self.addCleanup(libc.prctl, 36, old.value, 0, 0, 0)

    def launch(self, exit_early=False, ignore_term=False):
        marker = Path(self.tmp.name) / 'child.pid'
        child = ('import os, signal, time; from pathlib import Path; '
                 'signal.signal(signal.SIGINT, signal.SIG_IGN); '
                 + ('signal.signal(signal.SIGTERM, signal.SIG_IGN); ' if ignore_term else '')
                 + f'Path({str(marker)!r}).write_text(str(os.getpid())); time.sleep(60)')
        parent = ('import subprocess, sys, time; from pathlib import Path\n'
                  f'p = subprocess.Popen([sys.executable, "-c", {child!r}])\n'
                  f'while not Path({str(marker)!r}).exists(): time.sleep(.01)\n'
                  + ('sys.exit(7)\n' if exit_early else 'p.wait()\n'))
        group = OwnedLaunch([sys.executable, '-c', parent], self.tmp.name)
        def cleanup():
            if group._proc.returncode is None:
                group.send(signal.SIGKILL)
                until(lambda: not group.group_alive())
                group.reap()
            if marker.exists():
                child_pid = int(marker.read_text())
                try:
                    os.waitpid(child_pid, 0)
                except ChildProcessError:
                    pass
        self.addCleanup(cleanup)
        until(marker.exists)
        return group

    def test_normal_exit_without_children(self):
        group = OwnedLaunch([sys.executable, '-c', 'pass'], self.tmp.name)
        self.addCleanup(lambda: group.shutdown() if group._proc.returncode is None else None)
        until(group.leader_exited)
        self.assertFalse(group.group_alive())
        self.assertEqual(group.reap(), 0)

    def test_orphan_group_retained_and_reaped(self):
        group = self.launch(exit_early=True, ignore_term=True)
        until(group.leader_exited)
        self.assertTrue(group.group_alive())
        with self.assertRaises(RuntimeError):
            group.reap()
        group.send(signal.SIGINT)
        self.assertTrue(group.group_alive())
        group.send(signal.SIGKILL)
        until(lambda: not group.group_alive())
        self.assertEqual(group.reap(), 7)

    def test_operator_shutdown_escalates_without_touching_unowned_process(self):
        other = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                                 start_new_session=True)
        def cleanup_other():
            other.terminate()
            other.wait(timeout=3)
        self.addCleanup(cleanup_other)
        group = self.launch()
        self.assertTrue(group.shutdown())
        self.assertIsNone(other.poll())

    def test_manager_tick_keeps_ownership_until_group_empty(self):
        group = self.launch(exit_early=True, ignore_term=True)
        until(group.leader_exited)
        tree = ast.parse((SCRIPTS / 'robot_manager.py').read_text())
        manager = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Manager')
        methods = [n for n in manager.body if isinstance(n, ast.FunctionDef)
                   and n.name in ('running', 'begin_stop', 'tick')]
        scope = dict(time=time, signal=signal, json=json, BUSY=set(), String=lambda **kw: kw)
        exec(compile(ast.Module(body=methods, type_ignores=[]), 'manager methods', 'exec'), scope)
        model = type('ManagerMethods', (), {n.name: scope[n.name] for n in methods})()
        pub = SimpleNamespace(publish=lambda msg: None)
        model.__dict__.update(proc=group, stopping_at=None, ready=True, mode='lidar_mapping',
                              source='', active_map='', expected_map=None, initial_pending=False,
                              task_state='idle', last_log='', status_pub=pub, log_pub=pub,
                              status=lambda: {})
        model.tick()
        self.assertIs(model.proc, group)
        self.assertIsNotNone(model.stopping_at)
        self.assertFalse(model.ready)
        self.assertFalse(model.running())
        model.stopping_at -= 16
        model.tick()
        until(lambda: not group.group_alive())
        model.tick()
        self.assertIsNone(model.proc)
        self.assertIsNone(model.stopping_at)
        self.assertEqual(model.task_message, 'Owned launch exited: 7')


if __name__ == '__main__':
    unittest.main()
