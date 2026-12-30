"""ROS-free regression tests for degraded real hardware/operator startup."""
import ast
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


class OptionalGo2wStartup(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        for path in ('setup_go2w.sh', 'launch_real.sh', 'deploy/nx/autostart/start.sh',
                     'deploy/nx/autostart/start-operator.sh'):
            target = self.root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / path, target)
        (self.root / 'install').mkdir()
        for path in ('setup_hardware.sh', 'install/local_setup.bash', 'ros.bash', 'unitree.bash'):
            (self.root / path).write_text('true\n')
        (self.root / 'bin').mkdir()
        self.mock('ip', '''#!/bin/bash
case "$MOCK_LINK:$*" in
    missing:*) exit 1 ;;
    noip:*addr*) exit 0 ;;
    *:*-4*) echo '2: testdog inet 192.168.123.10/24 scope global testdog' ;;
    down:*link*) echo '2: testdog: <NO-CARRIER,UP>' ;;
    *:*) echo '2: testdog: <UP,LOWER_UP>' ;;
esac
''')
        self.mock('pgrep', '#!/bin/bash\nexit 1\n')
        self.mock('ros2', '#!/bin/bash\nprintf "%s\\n" "$CYCLONEDDS_URI" "$GO2W_DDS_AVAILABLE" "$@"\n')
        self.env = os.environ.copy()
        for key in ('CYCLONEDDS_URI_OVERRIDE', 'GO2W_NET_IFACE', 'CYCLONEDDS_URI'):
            self.env.pop(key, None)
        self.env.update(PATH=str(self.root / 'bin') + ':' + self.env['PATH'],
                        ROS_SETUP=str(self.root / 'ros.bash'),
                        UNITREE_SETUP=str(self.root / 'unitree.bash'),
                        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                        ENABLE_LIO_VELOCITY_AUTOSTART='false')

    def mock(self, name, content):
        path = self.root / 'bin' / name
        path.write_text(content)
        path.chmod(0o755)

    def launch(self, path, link, iface='testdog', *args):
        env = dict(self.env, MOCK_LINK=link)
        if iface is not None:
            env['GO2W_NET_IFACE'] = iface
        result = subprocess.run(['bash', str(self.root / path), *args], env=env,
                                text=True, capture_output=True, check=True)
        lines = result.stdout.splitlines()
        idx = next(i for i, line in enumerate(lines) if line.startswith('<CycloneDDS'))
        xml = ET.fromstring(lines[idx])
        interfaces = {e.get('name'): e.attrib for e in xml.iter()
                      if e.tag.split('}')[-1] == 'NetworkInterface'}
        return interfaces, lines[idx + 1], lines[idx + 2:]

    def test_both_services_start_without_dog(self):
        for link, iface in [('missing', 'testdog'), ('noip', 'testdog'),
                            ('down', 'testdog'), ('missing', None)]:
            with self.subTest(link=link, iface=iface):
                hw, ready, args = self.launch('deploy/nx/autostart/start.sh', link, iface)
                op, op_ready, op_args = self.launch('deploy/nx/autostart/start-operator.sh', link, iface)
                self.assertEqual(hw, op)
                self.assertIn('lo', hw)
                self.assertEqual(set(hw), {'lo'})
                self.assertEqual((ready, op_ready), ('false', 'false'))
                self.assertIn('use_go2w_driver:=false', args)
                self.assertIn('hardware.launch.py', args)
                self.assertIn('operator.launch.py', op_args)

    def test_healthy_link_keeps_go2w_and_explicit_disable(self):
        interfaces, ready, args = self.launch('launch_real.sh', 'up')
        self.assertEqual(set(interfaces), {'lo', 'testdog'})
        self.assertEqual(interfaces['testdog']['presence_required'], 'false')
        self.assertEqual(ready, 'true')
        self.assertNotIn('use_go2w_driver:=false', args)
        _, _, args = self.launch('launch_real.sh', 'up', 'testdog', 'use_go2w_driver:=false')
        self.assertIn('use_go2w_driver:=false', args)
        _, _, args = self.launch('launch_real.sh', 'missing', 'testdog', 'use_go2w_driver:=true')
        self.assertNotIn('use_go2w_driver:=true', args)
        self.assertIn('use_go2w_driver:=false', args)

    def test_manager_accepts_local_dds_but_not_unrelated_wifi(self):
        path = ROOT / 'src/outdoor_operator/scripts/robot_manager.py'
        tree = ast.parse(path.read_text())
        fn = next(x for x in tree.body if isinstance(x, ast.FunctionDef) and x.name == 'wired_environment')
        import types
        namespace = {'os': types.SimpleNamespace(environ={
            'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'GO2W_NET_IFACE': 'testdog'
        }), 'ET': ET}
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), namespace)
        for interfaces, accepted in [
            ('<NetworkInterface name="lo"/>', True),
            ('<NetworkInterface name="lo"/><NetworkInterface name="testdog"/>', True),
            ('<NetworkInterface name="wlan0"/>', False),
            ('<NetworkInterface autodetermine="true"/>', False),
        ]:
            namespace['os'].environ['CYCLONEDDS_URI'] = (
                '<CycloneDDS><Domain><General><Interfaces>' + interfaces +
                '</Interfaces></General></Domain></CycloneDDS>')
            if accepted:
                namespace['wired_environment']()
            else:
                with self.assertRaises(ValueError):
                    namespace['wired_environment']()


if __name__ == '__main__':
    unittest.main()
