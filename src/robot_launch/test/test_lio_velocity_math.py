import math
import unittest
import numpy as np
from robot_launch.lio_velocity_math import HeadingAlignment, velocity_base, velocity_local, yaw_enu, rz


class LioSpeedMathTest(unittest.TestCase):
    def test_mavlink_heading(self):
        self.assertAlmostEqual(yaw_enu(36000, 6), math.pi/2)
        self.assertAlmostEqual(yaw_enu(9000, 3), 0.)
        self.assertAlmostEqual(yaw_enu(18000, 6), -math.pi/2)
        for value, fix in [(0, 6), (65535, 6), (36001, 6), (9000, 2)]:
            with self.assertRaises(ValueError):
                yaw_enu(value, fix)

    def test_mount_rotation_and_lever_arm(self):
        # IMU is yawed 90deg relative to base and one metre ahead.
        R = rz(math.pi/2)
        q = [0., 0., math.sqrt(.5), math.sqrt(.5)]
        # Base rotates in place: IMU moves left in base frame, +x in IMU.
        # Use a small covariance so the lever-arm propagated uncertainty is valid.
        v, C, yaw = velocity_local(q, [1., 0., 0.], [0., 0., 1.],
                                   np.eye(6)*.001, R, np.array([1.,0.,0.]), np.zeros(3))
        np.testing.assert_allclose(v, 0., atol=1e-12)
        self.assertAlmostEqual(yaw, 0.)
        self.assertGreater(np.linalg.eigvalsh(C).min(), 0.)

    def test_base_monitor_reference_point_with_pitch_and_rotation(self):
        pitch = .419
        R = rz(.7) @ np.array([[math.cos(pitch),0,math.sin(pitch)], [0,1,0],
                               [-math.sin(pitch),0,math.cos(pitch)]])
        mount = np.array([.18,.12,.7])
        desired_base_velocity = np.array([1.,-.2,.05])
        omega_base = np.array([.1,-.3,.7])
        imu_v = R.T @ (desired_base_velocity + np.cross(omega_base,mount))
        imu_omega = R.T @ omega_base
        np.testing.assert_allclose(
            velocity_base(imu_v,imu_omega,R,mount,np.zeros(3)),
            desired_base_velocity,atol=1e-12)
        ref = np.array([.1,-.2,.3])
        np.testing.assert_allclose(
            velocity_base(imu_v,imu_omega,R,mount,ref),
            desired_base_velocity + np.cross(omega_base,ref),atol=1e-12)

    def test_base_monitor_rejects_nonfinite(self):
        with self.assertRaises(ValueError):
            velocity_base([np.nan,0,0],[0,0,0],np.eye(3),np.zeros(3),np.zeros(3))

    def test_forward_and_heading_rotation(self):
        R = rz(math.pi/2)
        q = [0., 0., math.sqrt(.5), math.sqrt(.5)]
        v, _, _ = velocity_local(q, [0.,-1.,0.], [0.,0.,0.],
                                 np.eye(6)*.001, R, np.zeros(3), np.zeros(3))
        np.testing.assert_allclose(v, [1,0,0], atol=1e-12)
        np.testing.assert_allclose(rz(math.pi/2)@v, [0,1,0], atol=1e-12)

    def test_nonzero_pitch(self):
        a = .4
        R = np.array([[math.cos(a),0,math.sin(a)], [0,1,0], [-math.sin(a),0,math.cos(a)]])
        q = [0.,math.sin(a/2),0.,math.cos(a/2)]
        v, _, heading = velocity_local(q, R.T@np.array([1.,0.,0.]), [0.,0.,0.],
                                     np.eye(6)*.001, R, np.zeros(3), np.zeros(3))
        np.testing.assert_allclose(v, [1,0,0], atol=1e-12)
        self.assertAlmostEqual(heading, 0.)

    def test_invalid_covariance(self):
        for covariance in [np.zeros((6,6)), np.eye(6), np.eye(6)*-0.01, np.eye(6)*np.nan]:
            with self.assertRaises(ValueError):
                velocity_local([0,0,0,1], [0,0,0], [0,0,0], covariance,
                               np.eye(3), np.zeros(3), np.zeros(3))

    def test_alignment_stationary_and_unique(self):
        a = HeadingAlignment()
        for _ in range(12):
            self.assertIsNone(a.update(0, 1., 0., True))
        self.assertIsNone(a.update(.1, 1., 0., False))
        for i in range(4):
            self.assertIsNone(a.update(i*.2, 1., 0., True))
        self.assertAlmostEqual(a.update(.8, 1., 0., True), 1.)
        self.assertAlmostEqual(a.update(1., 1.4, .4, False), 1.)
        with self.assertRaises(ValueError):
            a.update(1.2, 2., .4, False)
        self.assertIsNone(a.offset)

    def test_wrap_alignment(self):
        a = HeadingAlignment()
        for i in range(5):
            offset = a.update(i*.2, math.pi + (-1)**i*.01, 0., True)
        self.assertAlmostEqual(abs(offset), math.pi, delta=.01)


if __name__ == '__main__':
    unittest.main()
