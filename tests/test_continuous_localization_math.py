"""Map/ENU/LIO transform regression; does not require ROS."""
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/robot_launch'))
from robot_launch.continuous_localization_math import map_from_enu, compose, inverse

class ContinuousLocalizationMathTest(unittest.TestCase):
    def test_origin_and_yaw(self):
        R,t = map_from_enu([12, -4, 8, np.pi/2])
        np.testing.assert_allclose(R @ np.array([3, 0, 2])+t, [12,-1,10], atol=1e-10)

    def test_enu_lio_correction_and_fused_pose(self):
        M_E=map_from_enu([5,7,2,.4])
        M_L=map_from_enu([6,-3,4,-.8])
        E_L=compose(inverse(*M_E),M_L)
        R,t=compose(M_E,E_L)
        np.testing.assert_allclose(R,M_L[0],atol=1e-10)
        np.testing.assert_allclose(t,M_L[1],atol=1e-10)

    def test_nonfinite_reference_rejected(self):
        with self.assertRaises(ValueError):
            map_from_enu([0,0,0,float('nan')])
