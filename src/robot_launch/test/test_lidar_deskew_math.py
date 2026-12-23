import unittest
import numpy as np
from robot_launch.lidar_deskew_math import compensate, interpolate, rotate

class DeskewMathTest(unittest.TestCase):
    def setUp(self):
        self.t = np.array([0., .03333333, .06666667, .1])
        self.q = np.tile([0.,0.,0.,1.], (4,1))
        self.zero = np.zeros((4,3))
        self.query = np.array([0.,.025,.05,.075,.1])
        self.p = np.tile([2.,1.,0.], (5,1))

    def test_stationary(self):
        np.testing.assert_allclose(compensate(self.p, self.query, self.t, self.zero,
            self.q, np.array([.18,0,.7]), np.array([0.,0.,0.,1.]), .08), self.p)

    def test_translation(self):
        positions = np.column_stack([self.t, self.t*0, self.t*0])
        points = self.p - np.column_stack([self.query, self.query*0, self.query*0])
        got = compensate(points, self.query, self.t, positions, self.q,
                         np.zeros(3), self.q[0], .08)
        np.testing.assert_allclose(got, self.p - [.1,0,0], atol=1e-8)

    def test_rotation_with_lever_arm(self):
        q = np.column_stack([self.t*0, self.t*0, np.sin(self.t/2), np.cos(self.t/2)])
        actual = np.column_stack([self.query*0, self.query*0,
                                  np.sin(self.query/2), np.cos(self.query/2)])
        lever = np.array([.18,0,.7])
        inverse = actual * [-1,-1,-1,1]
        points = rotate(inverse,self.p)-lever
        got = compensate(points, self.query, self.t, self.zero, q, lever, self.q[0], .08)
        expected = rotate(inverse[-1],self.p)-lever
        np.testing.assert_allclose(got,expected,atol=1e-8)

    def test_reject_extrapolation_and_gap(self):
        for query, gap in [(np.array([.101]),.08),(np.array([.05]),.02)]:
            with self.assertRaises(ValueError):
                interpolate(self.t,self.zero,self.q,query,gap)

    def test_quaternion_sign(self):
        q = self.q.copy()
        q[1::2] *= -1
        _, got = interpolate(self.t,self.zero,q,self.query,.08)
        np.testing.assert_allclose(np.abs(got),np.tile([0,0,0,1],(5,1)))

if __name__ == '__main__':
    unittest.main()
