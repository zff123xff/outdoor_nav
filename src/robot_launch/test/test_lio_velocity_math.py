import unittest
import numpy as np
from robot_launch.lio_velocity_math import velocity_base, velocity_base_with_covariance


class LioSpeedMathTest(unittest.TestCase):
    def test_mount_rotation_and_lever_arm(self):
        R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        mount = np.array([1., 0., 0.])
        desired = np.array([0.4, -0.2, 0.1])
        omega_base = np.array([0.1, -0.3, 0.7])
        imu_v = R.T @ (desired + np.cross(omega_base, mount))
        imu_omega = R.T @ omega_base
        np.testing.assert_allclose(
            velocity_base(imu_v, imu_omega, R, mount, np.zeros(3)),
            desired, atol=1e-12)

    def test_reference_point_velocity_and_covariance(self):
        pitch = .419
        R = np.array([[np.cos(pitch), 0., np.sin(pitch)],
                      [0., 1., 0.],
                      [-np.sin(pitch), 0., np.cos(pitch)]])
        mount = np.array([.18, .12, .7])
        desired = np.array([1., -.2, .05])
        omega_base = np.array([.1, -.3, .7])
        imu_v = R.T @ (desired + np.cross(omega_base, mount))
        imu_omega = R.T @ omega_base
        reference = np.array([.1, -.2, .3])
        velocity, covariance = velocity_base_with_covariance(
            imu_v, imu_omega, np.eye(6)*.001, R, mount, reference)
        np.testing.assert_allclose(
            velocity, desired + np.cross(omega_base, reference), atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(covariance).min(), 0.)
        self.assertLessEqual(np.linalg.eigvalsh(covariance).max(), .30**2)

    def test_nonfinite_input_rejected(self):
        with self.assertRaises(ValueError):
            velocity_base([np.nan, 0., 0.], [0., 0., 0.],
                          np.eye(3), np.zeros(3), np.zeros(3))

    def test_invalid_covariance_rejected(self):
        for covariance in (np.zeros((6, 6)), np.eye(6),
                           np.eye(6)*-0.01, np.eye(6)*np.nan):
            with self.assertRaises(ValueError):
                velocity_base_with_covariance(
                    [0., 0., 0.], [0., 0., 0.], covariance,
                    np.eye(3), np.zeros(3), np.zeros(3))


if __name__ == '__main__':
    unittest.main()
