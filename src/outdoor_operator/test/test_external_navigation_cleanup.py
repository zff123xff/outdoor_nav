"""Test exact match rules and process-id-safe local cleanup without ROS."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from external_navigation_cleanup import identify, cleanup, matches


class CleanupTest(unittest.TestCase):
    def setUp(self):
        self.workspace = Path('/tmp/test_workspace')
        self.ns = 'robot_1'

    def node(self, pkg, exe, name, namespace='robot_1'):
        path = str(self.workspace / 'install' / pkg / 'lib' / pkg / exe)
        return [path, '--ros-args', '-r', '__node:='+name, '-r', '__ns:=/'+namespace]

    def test_precise_node(self):
        for pkg, exe, name in [('nav2_controller','controller_server','controller_server'),
            ('co_search_nav','co_search_executor','area_search_co_search'),
            ('nav2_input_bridge','input_bridge_node','nav2_input_bridge'),
            ('robot_launch','lidar_deskew','lidar_deskew'),
            ('fast_lio','fastlio_mapping','fast_lio')]:
            args = self.node(pkg, exe, name)
            self.assertEqual(identify(args,self.workspace,self.ns,self.workspace),name)
            self.assertIsNone(identify(args,self.workspace,'robot_2',self.workspace))
            self.assertIsNone(identify(args+['-r','__ns:=/robot_2'],self.workspace,self.ns,self.workspace))

    def test_never_hardware(self):
        for pkg, exe, name in [('mavros','mavros_node','mavros'),
                              ('livox_ros_driver2','livox_ros_driver2_node','livox_lidar_publisher'),
                              ('go2w_driver','go2w_driver','go2w_driver'),
                              ('fast_lio','fastlio_mapping','fast_lio_gps'),
                              ('robot_launch','lio_velocity_bridge','lio_velocity_bridge'),
                              ('tf2_ros','static_transform_publisher','base_link_to_lidar_tf')]:
            self.assertIsNone(identify(self.node(pkg,exe,name),self.workspace,self.ns,self.workspace))

    def test_only_navigation_launch(self):
        args = ['/usr/bin/python3','/opt/ros/humble/bin/ros2','launch','robot_launch','real.launch.py',
                'robot_namespace:=robot_1','use_mid360:=false','use_go2w_driver:=false',
                'use_mavros:=false','use_foxglove:=false']
        self.assertEqual(identify(args,self.workspace,self.ns,self.workspace),'navigation-only launch')
        self.assertIsNone(identify(args[:-1],self.workspace,self.ns,self.workspace))
        self.assertIsNone(identify(args+['use_mavros:=true'],self.workspace,self.ns,self.workspace))
        current = args[:6] + ['navigation_only:=true']
        self.assertEqual(identify(current,self.workspace,self.ns,self.workspace),'navigation-only launch')
        self.assertIsNone(identify(current[:-1],self.workspace,self.ns,self.workspace))
        self.assertIsNone(identify(current+['use_mid360:=true'],self.workspace,self.ns,self.workspace))
        self.assertIsNone(identify(current,self.workspace,'robot_2',self.workspace))

    def test_other_workspace_and_name(self):
        a = self.node('nav2_controller','controller_server','controller_server')
        self.assertIsNone(identify(a,Path('/other'),self.ns,Path('/other')))
        self.assertIsNone(identify(self.node('foo','foo','controller_server'),self.workspace,self.ns,self.workspace))

    @unittest.skipUnless(hasattr(os,'pidfd_open'), 'requires pidfd support')
    def test_actual_process_cleanup_preserves_other_namespace(self):
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp)
            path = workspace/'install/nav2_controller/lib/nav2_controller/controller_server'
            path.parent.mkdir(parents=True)
            path.write_text('import time\ntime.sleep(120)\n')
            children = []
            try:
                for ns in ('robot_1','robot_2'):
                    children.append(subprocess.Popen([sys.executable,str(path),'--ros-args','-r',
                        '__node:=controller_server','-r','__ns:=/'+ns],cwd=tmp))
                deadline = time.monotonic()+2
                while not matches(workspace,'robot_1') and time.monotonic()<deadline:
                    time.sleep(.02)
                self.assertTrue(matches(workspace,'robot_1'))
                self.assertFalse(cleanup(workspace,'robot_1',lambda _:None))
                children[0].wait(timeout=2)
                self.assertIsNone(children[1].poll())
            finally:
                for proc in children:
                    if proc.poll() is None:
                        proc.kill()
                    proc.wait()

if __name__ == '__main__':
    unittest.main()
