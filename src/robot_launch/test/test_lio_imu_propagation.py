import math
import unittest
import numpy as np
from robot_launch.lio_imu_propagation import ImuPropagation, rotation, matrix_quat


def seed(q=(0,0,0,1), velocity=(0,0,0), acc=(0,0,9.81),
         gyro=(0,0,0), ba=(0,0,0), bg=(0,0,0), scale=1.):
    return ImuPropagation(1_000_000_000, q, velocity, np.eye(6)*.001,
                          ba,bg,[0,0,-9.81],acc,gyro,scale,[.001]*4)


class TestPropagation(unittest.TestCase):
    def test_stationary_tilt_scale_and_bias(self):
        q = [0, math.sin(.3), 0, math.cos(.3)]
        ba = np.array([.1,-.2,.3])
        bg = [.01,-.02,.03]
        a = (rotation(q).T@np.array([0,0,9.81])+ba)/2
        p = seed(q=q,acc=a,gyro=bg,ba=ba,bg=bg,scale=2.)
        for i in range(1,21):
            p.advance(p.start+i*5_000_000,a,bg)
        q_out,v,w,C = p.observation()
        np.testing.assert_allclose(v,0,atol=1e-10)
        np.testing.assert_allclose(w,0,atol=1e-10)
        np.testing.assert_allclose(rotation(q_out),rotation(q),atol=1e-10)
        self.assertGreater(np.trace(C), .006)

    def test_acceleration_between_lidar_scans(self):
        p = seed(acc=[2,0,9.81])
        for i in range(1,21):
            p.advance(p.start+i*5_000_000,[2,0,9.81],[0,0,0])
        np.testing.assert_allclose(p.observation()[1],[.2,0,0],atol=1e-10)

    def test_body_rotation_preserves_world_velocity(self):
        p = seed(velocity=[1,0,0],gyro=[0,0,1])
        for i in range(1,21):
            p.advance(p.start+i*5_000_000,[0,0,9.81],[0,0,1])
        q,v,w,C = p.observation()
        np.testing.assert_allclose(v,[math.cos(.1),-math.sin(.1),0],atol=1e-10)
        np.testing.assert_allclose(w,[0,0,1])
        np.testing.assert_allclose(rotation(matrix_quat(rotation(q))),rotation(q),atol=1e-10)
        self.assertGreater(np.linalg.eigvalsh(C).min(),0)

    def test_variable_imu_intervals(self):
        p = seed(acc=[2,0,9.81])
        for offset in [5_000_000, 21_049_000, 78_752_000, 250_000_000]:
            p.advance(p.start+offset,[2,0,9.81],[0,0,0])
        np.testing.assert_allclose(p.observation()[1],[.5,0,0],atol=1e-10)

    def test_invalid_duplicate_horizon(self):
        for offset in [0,-1]:
            p = seed()
            with self.assertRaises(ValueError):
                p.advance(p.start+offset,[0,0,9.81],[0,0,0])
        p = seed()
        for i in range(1,51):
            p.advance(p.start+i*5_000_000,[0,0,9.81],[0,0,0])
        with self.assertRaises(ValueError):
            p.advance(p.start+255_000_000,[0,0,9.81],[0,0,0])

    def test_quaternion_near_pi(self):
        for axis in np.eye(3):
            q=np.r_[axis,0.]
            np.testing.assert_allclose(rotation(matrix_quat(rotation(q))),rotation(q),atol=1e-10)
