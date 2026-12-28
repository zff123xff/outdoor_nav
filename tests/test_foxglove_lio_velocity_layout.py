"""Verify the shipped native Plot layouts feed only read-only diagnostics."""
import ast
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class VelocityLayoutTest(unittest.TestCase):
    def test_layouts_and_sample_time(self):
        for path in (ROOT/'tools/foxglove_operator/layouts').glob('*.json'):
            with self.subTest(layout=path.name):
                data = json.loads(path.read_text())
                config = data['configById']
                tabs = config['Tab!3ssda00']['tabs']
                tab, = [t for t in tabs if t['title']=='激光与飞控速度']
                panels = [tab['layout'][half][side] for half in ('first','second')
                          for side in ('first','second')]
                self.assertEqual(len(set(panels)),4)
                for axis, panel in zip('xyz',panels[:3]):
                    paths = config[panel]['paths']
                    self.assertEqual([p['value'] for p in paths], [
                        f'/robot_1/lio_velocity/raw_base.twist.linear.{axis}',
                        f'/robot_1/lio_velocity/propagated_base.twist.linear.{axis}',
                        f'/robot_1/mavros/odom.twist.twist.linear.{axis}'])
                    self.assertTrue(all(p['timestampMethod']=='headerStamp' for p in paths))
                    self.assertTrue(config[panel]['showLegend'])
                self.assertEqual(config[panels[3]]['topicPath'],'/robot_1/lio_velocity/status')

    def test_operator_topic_allowlist_read_only(self):
        tree=ast.parse((ROOT/'src/outdoor_operator/launch/operator.launch.py').read_text())
        names=next(n.value for n in ast.walk(tree) if isinstance(n,ast.Assign) and
                   any(isinstance(t,ast.Name) and t.id=='names' for t in n.targets))
        names=ast.literal_eval(names)
        self.assertTrue({'lio_velocity/raw_base','lio_velocity/propagated_base',
                         'lio_velocity/status','mavros/odom'} <= set(names))
        client=next(v for n in ast.walk(tree) if isinstance(n,ast.Dict)
                    for k,v in zip(n.keys,n.values)
                    if isinstance(k,ast.Constant) and k.value=='client_topic_whitelist')
        self.assertNotIn('lio_velocity',ast.unparse(client))
        self.assertNotIn('mavros',ast.unparse(client))
        # Mapping diagnostics must be visible through the read-only bridge.
        self.assertTrue({'mapping/slam/incremental_tentative_cloud',
                         'mapping/slam/incremental_mapping_status',
                         'mapping/lio_mapping_quality'} <= set(names))
        self.assertNotIn('incremental_',ast.unparse(client))
        self.assertNotIn('lio_mapping_quality',ast.unparse(client))


if __name__ == '__main__':
    unittest.main()
