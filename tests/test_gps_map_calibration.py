import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'calibrate_gps_map.py'
spec = importlib.util.spec_from_file_location('calibrate_gps_map',SCRIPT)
cal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cal)

class CalibrationTest(unittest.TestCase):
    def data(self, yaw=73.0):
        origin = (30.8135729,120.8344527,9.667596)
        angle = math.radians(yaw)
        c,s=math.cos(angle),math.sin(angle)
        points=[(12.,-9.,.1),(42.,-4.,.2),(16.,23.,-.1),(40.,32.,.2)]
        rows=[{'map_xyz':p,'lla':cal.enu_to_lla(c*p[0]-s*p[1],s*p[0]+c*p[1],p[2],*origin)} for p in points]
        return origin,rows

    def test_infers_origin_and_positive_yaw(self):
        origin,rows=self.data()
        result=cal.solve(rows)
        actual=tuple(result['reference_origin'][k] for k in ('latitude','longitude','altitude'))
        self.assertLess(math.dist(cal.lla_to_enu(*actual,*origin),(0.,0.,0.)),.001)
        self.assertAlmostEqual(result['map_yaw_deg'],73.,places=3)
        self.assertLess(result['calibration']['horizontal_rms_m'],.001)

    def test_negative_yaw(self):
        _,rows=self.data(-120.)
        self.assertAlmostEqual(cal.solve(rows)['map_yaw_deg'],-120.,places=3)

    def test_rejects_bad_fix(self):
        origin,rows=self.data()
        rows[2]['lla']=cal.enu_to_lla(200.,200.,0.,*origin)
        with self.assertRaises(ValueError):
            cal.solve(rows)

    def test_minimum_points_and_baseline(self):
        _,rows=self.data()
        with self.assertRaises(ValueError):
            cal.solve(rows[:2])
        with self.assertRaises(ValueError):
            cal.solve(rows,min_baseline=100.)

    def test_offset_rotates_in_map(self):
        quat=SimpleNamespace(x=0.,y=0.,z=math.sqrt(.5),w=math.sqrt(.5))
        actual=cal.rotate_offset(quat,(1.,0.,.3))
        self.assertLess(math.dist(actual,(0.,1.,.3)),1e-9)

if __name__=='__main__':
    unittest.main()
