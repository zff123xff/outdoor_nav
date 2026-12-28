"""Regression tests for FCU position reset admission; no ROS required."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/robot_launch'))
from robot_launch.position_jump_recovery import PositionJumpRecovery, horizontal_distance_m


class TestPositionJumpRecovery(unittest.TestCase):
    def setUp(self):
        self.r = PositionJumpRecovery()
        self.r.begin(100)

    def update(self, now, healthy=True, odom=101, preview=101, estimator=101, distance=.2):
        return self.r.update(now, healthy, odom, preview, estimator, distance)

    def test_normal_path_unmodified(self):
        r = PositionJumpRecovery()
        self.assertTrue(r.update(0., True, 0, 0, 0, float('inf')))
        self.assertFalse(r.update(0., False, 0, 0, 0, 0.))

    def test_post_reset_observations_required(self):
        for key in ('odom', 'preview', 'estimator'):
            for stamp in (0, 99, 100):
                self.assertFalse(self.update(0., **{key: stamp}))
                self.assertIsNone(self.r.stable_since)
        self.assertTrue(self.r.active)

    def test_stable_full_second_before_readmission(self):
        for i in range(10):
            self.assertFalse(self.update(i/10))
        self.assertTrue(self.update(1.))
        self.assertFalse(self.r.active)

    def test_invalid_observation_resets_window(self):
        for i in range(10):
            self.assertFalse(self.update(i/10))
        self.assertFalse(self.update(1., healthy=False))
        for i in range(10):
            self.assertFalse(self.update(2+i/10))
        self.assertTrue(self.update(3.))

    def test_horizontal_disagreement_blocks_recovery(self):
        for distance in (2., 9.043, float('inf'), float('nan'), -1.):
            self.assertFalse(self.update(1., distance=distance))
            self.assertIsNone(self.r.stable_since)

    def test_vertical_disagreement_does_not_block_recovery(self):
        # Real indoor observation: centimetre horizontal error, 4.56 m height gap.
        distance = horizontal_distance_m((-4.59656, -.130956, -4.319769),
                                         (-4.609006, -.168357, .236346))
        self.assertAlmostEqual(distance, .039418, places=5)
        for i in range(10):
            self.assertFalse(self.update(i/10, distance=distance))
        self.assertTrue(self.update(1., distance=distance))
        self.assertFalse(self.r.active)

    def test_stalled_or_backward_timer_restarts_window(self):
        self.assertFalse(self.update(0.))
        self.assertFalse(self.update(.1))
        self.assertFalse(self.update(2.))
        self.assertEqual(self.r.stable_since, 2.)
        self.assertFalse(self.update(1.9))
        self.assertEqual(self.r.stable_since, 1.9)

    def test_second_jump_requires_new_observations(self):
        self.assertFalse(self.update(0.))
        self.r.begin(200)
        self.assertFalse(self.update(1.))
        self.assertIsNone(self.r.stable_since)
        for i in range(10):
            self.assertFalse(self.update(2+i/10, odom=201, preview=201, estimator=201))
        self.assertTrue(self.update(3., odom=201, preview=201, estimator=201))


if __name__ == '__main__':
    unittest.main()
