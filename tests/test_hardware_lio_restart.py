"""Regression checks for the hardware-owned LIO failure/exit contract."""
import ast
import configparser
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
AIDING = ROOT / 'src/robot_launch/robot_launch/bringup/gps_lio_aiding.py'


def exit_callback():
    # Run the actual callback without requiring ROS on source-only CI.
    tree = ast.parse(AIDING.read_text())
    callback = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'auxiliary_lio_exited')
    scope = {}
    exec(compile(ast.Module(body=[callback], type_ignores=[]), str(AIDING), 'exec'), scope)
    return scope[callback.name]


class HardwareLioRestartTest(unittest.TestCase):
    def test_failure_escalates_only_outside_shutdown(self):
        callback = exit_callback()
        for code in (1, -11):
            with self.assertRaisesRegex(RuntimeError, f'code {code}'):
                callback(SimpleNamespace(returncode=code), SimpleNamespace(is_shutdown=False))
        for code, shutting_down in ((0, False), (0, True), (-2, True), (1, True)):
            self.assertEqual(callback(SimpleNamespace(returncode=code),
                                      SimpleNamespace(is_shutdown=shutting_down)), [])

    def test_systemd_restart_budget(self):
        unit = configparser.ConfigParser()
        unit.read(ROOT / 'deploy/nx/autostart/outdoor-real.service')
        self.assertEqual(unit['Unit'].getint('StartLimitIntervalSec'), 120)
        self.assertEqual(unit['Unit'].getint('StartLimitBurst'), 3)
        self.assertEqual(unit['Service']['Restart'], 'on-failure')
        self.assertEqual(unit['Service'].getint('RestartSec'), 5)
        self.assertEqual(unit['Service']['KillMode'], 'control-group')

    def test_shells_preserve_launch_exit_status(self):
        # Run both actual entrypoints with inert dependencies and no ROS/hardware.
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            deployment = base / 'deploy/nx/autostart'
            deployment.mkdir(parents=True)
            # Some source-only CI containers do not mount /sys/class/net.
            # Redirect only the interface existence probe to a fake sysfs.
            fake_net = base / 'sys/class/net'
            (fake_net / 'lo').mkdir(parents=True)
            (deployment / 'start.sh').write_text(
                (ROOT / 'deploy/nx/autostart/start.sh').read_text().replace(
                    '/sys/class/net/', str(fake_net) + '/'))
            shutil.copy(ROOT / 'launch_real.sh', base)
            (base / 'install').mkdir()
            for setup in ('setup_go2w.sh', 'ros.bash', 'unitree.bash', 'install/local_setup.bash'):
                (base / setup).write_text('true\n')
            tools = base / 'bin'
            tools.mkdir()
            for name, body in (
                ('ip', "echo '1: lo inet 127.0.0.1/8 scope global lo'"),
                ('pgrep', 'exit 1'),
                ('ros2', 'exit "$TEST_LAUNCH_RC"'),
            ):
                script = tools / name
                script.write_text('#!/bin/bash\n' + body + '\n')
                script.chmod(0o755)
            env = dict(os.environ, PATH=f"{tools}:{os.environ['PATH']}",
                       ROS_SETUP=str(base / 'ros.bash'), UNITREE_SETUP=str(base / 'unitree.bash'),
                       GO2W_NET_IFACE='lo', ENABLE_LIO_VELOCITY_AUTOSTART='false')
            for code in (0, 1, 7):
                result = subprocess.run(['bash', str(deployment / 'start.sh')],
                                        env=dict(env, TEST_LAUNCH_RC=str(code)),
                                        capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, code, result.stderr)

    def test_real_ros_launch_exit_code_when_available(self):
        if importlib.util.find_spec('launch') is None:
            self.skipTest('ROS 2 launch not installed')
        from launch import LaunchDescription, LaunchService
        from launch.actions import ExecuteProcess, RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        # Import the real module, not only its AST. In Humble, unavailable
        # actions must fail this test rather than being mistaken for missing ROS.
        sys.path.insert(0, str(ROOT / 'src/robot_launch'))
        try:
            from robot_launch.bringup.gps_lio_aiding import auxiliary_lio_exited
        finally:
            sys.path.pop(0)
        for code, expected in ((0, 0), (7, 1)):
            process = ExecuteProcess(cmd=[sys.executable, '-c', f'raise SystemExit({code})'])
            service = LaunchService()
            service.include_launch_description(LaunchDescription([
                RegisterEventHandler(OnProcessExit(target_action=process,
                                                   on_exit=auxiliary_lio_exited)),
                process,
            ]))
            self.assertEqual(service.run(), expected)

    def test_nominal_50_hz_keeps_real_sample_stamps(self):
        path = ROOT / 'src/robot_launch/robot_launch/lio_velocity_bridge.py'
        tree = ast.parse(path.read_text())
        on_imu = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'on_imu')
        throttle = next(n.test for n in ast.walk(on_imu) if isinstance(n, ast.If)
                        and 'last_output_ns' in ast.unparse(n.test))
        gate = compile(ast.Expression(throttle), str(path), 'eval')
        state = SimpleNamespace(last_output_ns=0, last_output_mono=0.0)
        stamps = []
        for ns in range(5_000_000, 1_000_000_001, 5_000_000):
            mono = ns / 1e9
            if not eval(gate, {'self': state, 'ns': ns, 'mono': mono}):
                stamps.append(ns)
                state.last_output_ns, state.last_output_mono = ns, mono
        self.assertEqual(len(stamps), 50)
        self.assertEqual(stamps, list(range(20_000_000, 1_000_000_001, 20_000_000)))
        self.assertTrue(eval(gate, {'self': state, 'ns': stamps[-1], 'mono': 2.0}))
        self.assertTrue(eval(gate, {'self': state, 'ns': stamps[-1] + 20_000_000, 'mono': 1.001}))


if __name__ == '__main__':
    unittest.main()
