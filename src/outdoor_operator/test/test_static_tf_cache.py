"""Regression tests for static TF snapshot and publisher lifecycle."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from static_tf_cache import StaticTfCache


def tf(parent, child, x=0):
    return SimpleNamespace(header=SimpleNamespace(frame_id=parent),
                           child_frame_id=child, x=x)


class StaticTfCacheTest(unittest.TestCase):
    def setUp(self):
        self.cache = StaticTfCache('/robot_1')
        self.cache.reconcile({b'gps', b'lidar', b'imu'})

    def test_aggregates_and_replaces_by_child(self):
        generation = self.cache.generation
        self.cache.receive(generation, [tf('robot_1/map', 'robot_1/odom')])
        self.cache.receive(generation, [tf('robot_1/base_link', 'robot_1/livox_frame'),
                                        tf('robot_1/livox_frame', 'robot_1/imu_link')])
        self.cache.receive(generation, [tf('robot_1/base_link', 'robot_1/livox_frame', 3)])
        values = self.cache.snapshot()
        self.assertEqual(len(values), 3)
        self.assertEqual(next(t.x for t in values if t.child_frame_id.endswith('livox_frame')), 3)
        self.assertEqual(self.cache.snapshot(), values)
        self.assertFalse(self.cache.reconcile({b'imu', b'gps', b'lidar'}))

    def test_publisher_exit_rebuilds_without_old_navigation_edge(self):
        old = self.cache.generation
        gps = tf('robot_1/map', 'robot_1/odom')
        lidar = tf('robot_1/base_link', 'robot_1/livox_frame')
        self.cache.receive(old, [gps, lidar])
        self.assertTrue(self.cache.reconcile({b'lidar', b'imu'}))
        self.assertEqual(self.cache.snapshot(), [])
        self.cache.receive(old, [gps])  # queued callback from destroyed reader
        self.cache.receive(self.cache.generation, [lidar])
        self.assertEqual(self.cache.snapshot(), [lidar])

    def test_publisher_restart_same_node_name(self):
        previous = self.cache.generation
        self.assertTrue(self.cache.reconcile({b'new-gps', b'lidar', b'imu'}))
        self.assertNotEqual(previous, self.cache.generation)

    def test_filters_other_robots_and_invalid_frames(self):
        self.cache.receive(self.cache.generation, [
            tf('robot_2/map', 'robot_2/odom'),
            tf('', 'robot_1/base_link'),
            tf('robot_1/base_link', 'robot_1/base_link'),
            tf('earth', 'robot_1/map')])
        self.assertEqual([t.child_frame_id for t in self.cache.snapshot()], ['robot_1/map'])


if __name__ == '__main__':
    unittest.main()
