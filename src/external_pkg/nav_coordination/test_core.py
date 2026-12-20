"""Safety decisions without starting ROS or hardware."""
import unittest
from types import SimpleNamespace
from nav_coordination.core import Freshness, TaskLease, VelocityGate, finite_twist, gps_fix_quality


class CoordinationCoreTests(unittest.TestCase):
    def test_task_lease_ownership_and_expiry(self):
        lease = TaskLease('lidar_mapping', 2.0)
        self.assertEqual(lease.acquire('a', 'road_network', True, 10), (False, 'MODE_MISMATCH'))
        self.assertEqual(lease.acquire('a', 'indoor_explore', False, 10), (False, 'LOCALIZATION_NOT_READY'))
        self.assertEqual(lease.acquire('a', 'indoor_explore', True, 10), (True, 'ACQUIRED'))
        self.assertEqual(lease.acquire('b', 'indoor_explore', True, 10.5), (False, 'TASK_BUSY'))
        self.assertEqual(lease.release('b'), (False, 'NOT_OWNER'))
        self.assertEqual(lease.renew('a', 11), (True, 'RENEWED'))
        self.assertEqual(lease.expire(13.1), 'a')
        self.assertIsNone(lease.request_id)

    def test_freshness_requires_every_source(self):
        state = Freshness(1, 3, 1)
        self.assertFalse(state.check(10)[0])
        state.odom_at = state.cloud_at = state.tf_at = 10
        state.localization_ok = True
        self.assertTrue(state.check(10.5)[0])
        self.assertIn('ODOM_STALE', state.check(11.1)[1])
        state.localization_ok = False
        self.assertIn('LOCALIZATION_NOT_READY', state.check(10.5)[1])


    def test_gps_fix_quality_rejects_no_fix_and_invalid_coordinates(self):
        unknown = 0
        covariance = [0.0] * 9
        self.assertFalse(gps_fix_quality(-1, 30.0, 120.0, 10.0, unknown,
                                         covariance, unknown, 2.5, False)[0])
        self.assertFalse(gps_fix_quality(0, float('nan'), 120.0, 10.0, unknown,
                                         covariance, unknown, 2.5, False)[0])

    def test_gps_covariance_accuracy_gate(self):
        known = 2
        covariance = [1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0]
        self.assertTrue(gps_fix_quality(0, 30.0, 120.0, 10.0, known,
                                        covariance, 0, 2.5, True)[0])
        covariance[4] = 16.0
        self.assertFalse(gps_fix_quality(0, 30.0, 120.0, 10.0, known,
                                         covariance, 0, 2.5, True)[0])
        self.assertFalse(gps_fix_quality(0, 30.0, 120.0, 10.0, 0,
                                         [0.0] * 9, 0, 2.5, True)[0])

    def test_indoor_mode_rejects_legacy_road_tasks(self):
        lease = TaskLease('network_nav', 2.0)
        self.assertEqual(lease.acquire('a', 'road_network', True, 10), (False, 'MODE_MISMATCH'))

    def test_gate_fails_closed_on_stale_or_missing_inputs(self):
        gate = VelocityGate(.35, .5, .5)
        self.assertTrue(gate.allowed(10.2, 10, 10, True, 10, True))
        self.assertFalse(gate.allowed(10.4, 10, 10, True, 10, True))
        self.assertFalse(gate.allowed(10.2, 10, 10, False, 10, True))
        self.assertFalse(gate.allowed(10.2, 10, 10, True, 10, False))
        self.assertFalse(gate.allowed(10.6, 10.5, 10, True, 10.5, True))
        twist = SimpleNamespace(linear=SimpleNamespace(x=float('nan'), y=0, z=0),
                                angular=SimpleNamespace(x=0, y=0, z=0))
        self.assertFalse(finite_twist(twist))


if __name__ == '__main__':
    unittest.main()
