import unittest
from pathlib import Path
import numpy as np

from robot_launch.bringup.tf_extrinsics import read_lio_velocity_parameters
from robot_launch.ev_covariance import (
    PositionLease, checked_covariance, reference_covariance, rotate_anchor_covariance,
    recover_position_weight)
from robot_launch.lio_imu_propagation import ImuPropagation


class TestPositionCovariance(unittest.TestCase):
    def setUp(self):
        self.obs = 1_000_000_000
        self.anchor = np.array([110., -22., 0.])
        self.floor = np.square([.5, .5, 1., .1, .1, .1])
        self.cov = np.diag([.4, .04, .04, .002, .002, .002])
        self.lease = PositionLease(np.eye(3), np.zeros(3), self.anchor,
                                   self.cov, self.obs, self.obs+500_000_000, .5)

    def test_direction_and_cross_terms_follow_map_yaw(self):
        R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        self.cov[0, 5] = self.cov[5, 0] = .01
        C = rotate_anchor_covariance(self.cov.ravel(), R)
        self.assertAlmostEqual(C[1, 5], .01)
        self.assertAlmostEqual(C[1, 1], .4)
        self.assertAlmostEqual(C[0, 0], .04)
        np.testing.assert_allclose(rotate_anchor_covariance(C, R.T), self.cov)

    def test_held_transform_age_is_observation_age(self):
        def at(seconds):
            return reference_covariance(
                self.lease, np.eye(6)*.01, self.anchor, np.zeros(3),
                self.obs + seconds*10**9, self.floor, .05)
        expected = self.floor + self.cov.diagonal() + .01
        np.testing.assert_allclose(at(0).diagonal(), expected)
        np.testing.assert_allclose((at(60)-at(0)).diagonal(), [9., 9., 9., 0., 0., 0.])
        with self.assertRaises(ValueError):
            at(-1)

    def test_lever_arms_use_separate_pivots(self):
        # 2 m from the matched IMU and 1 m of IMU->reference lever arm.
        C = reference_covariance(
            self.lease, np.eye(6)*.01, self.anchor+[2., 0., 0.],
            np.array([1., 0., 0.]), self.obs, self.floor, .05)
        self.assertAlmostEqual(C[1, 1], .25 + .01 + .01 + .04 + 9*.002)
        self.assertAlmostEqual(C[1, 5], .01 + 3*.002)
        self.assertTrue(np.linalg.eigvalsh(C).min() > 0.)

    def test_deadline_cannot_be_extended_by_network_delay_or_clock_rollback(self):
        live = self.lease.active
        self.assertTrue(live(self.obs, self.obs+490_000_000, .49))
        self.assertFalse(live(self.obs, self.obs+500_000_000, .49))
        self.assertFalse(live(self.obs, self.obs, .51))
        self.assertFalse(live(self.obs-1, self.obs, .1))

    def test_invalid_quality_is_not_zero_noise(self):
        for bad in [np.zeros((6, 6)), np.eye(6)*np.nan, -np.eye(6), np.triu(np.ones((6, 6)))]:
            with self.assertRaises(ValueError):
                checked_covariance(bad, positive=True)

    def test_inertial_growth_without_double_counting(self):
        zero = np.zeros(3)
        state = ImuPropagation(self.obs, [0., 0., 0., 1.], zero, np.eye(6)*.02,
                               zero, zero, [0., 0., -9.81], [0., 0., 9.81], zero,
                               1., [.001]*4, pose_covariance=self.cov)
        np.testing.assert_allclose(state.propagated_pose_covariance(), self.cov)
        state.advance(self.obs + 100_000_000, [0., 0., 9.81], zero)
        C = state.propagated_pose_covariance()
        self.assertTrue(np.all(C.diagonal() > self.cov.diagonal()))
        np.testing.assert_array_equal(C, state.propagated_pose_covariance())
        np.testing.assert_array_equal(state.pose_cov, self.cov)

    def test_immediate_downweight_slow_recovery(self):
        previous = np.eye(6)
        target = np.diag([.1, 4., 1., 2., 2., 2.])
        result = recover_position_weight(target, previous, 1., 1.)
        self.assertAlmostEqual(result[0, 0], .1 + .9 / np.e)
        self.assertEqual(result[1, 1], 4.)
        self.assertGreaterEqual(np.linalg.eigvalsh(result - target).min(), 0.)
        half = recover_position_weight(target, previous, .5, 1.)
        np.testing.assert_allclose(recover_position_weight(target, half, .5, 1.), result)

    def test_hardware_yaml(self):
        path = Path(__file__).resolve().parents[1] / 'config' / 'go2w_nav2.yaml'
        params = read_lio_velocity_parameters(path, 'test_robot')
        self.assertEqual(params['ev_drift_mps'], .05)
        np.testing.assert_allclose(np.square(params['ev_pose_stddev']), self.floor)
