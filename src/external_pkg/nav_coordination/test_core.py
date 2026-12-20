"""Safety decisions without starting ROS or hardware."""
import unittest
from types import SimpleNamespace
from nav_coordination.core import Freshness, TaskLease, VelocityGate, finite_twist, StampedCommandFreshness, gps_fix_quality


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
        covariance = [1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 9.0]
        self.assertTrue(gps_fix_quality(0, 30.0, 120.0, 10.0, 2,
                                        covariance, 0, 2.5, True)[0])
        covariance[4] = 16.0
        self.assertFalse(gps_fix_quality(0, 30.0, 120.0, 10.0, 2,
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

    def test_original_stamp_never_renews_on_receive(self):
        gate = StampedCommandFreshness(.3)
        self.assertTrue(gate.accept(1000000000, 1100000000, 10.0))
        self.assertTrue(gate.accept(1000000000, 1200000000, 10.1))
        self.assertFalse(gate.fresh(1250000000, 10.21))
        self.assertFalse(gate.accept(1000000000, 1400000000, 10.4))

    def test_old_packet_does_not_extend_stop_barrier(self):
        gate = StampedCommandFreshness(.3)
        gate.revoke(2000000000)
        self.assertFalse(gate.accept(1950000000, 2100000000, 10.0))
        self.assertEqual(gate.barrier_ns, 2000000000)
        self.assertTrue(gate.accept(2050000000, 2150000000, 10.05))
        self.assertFalse(gate.accept(2040000000, 2160000000, 10.06))
        self.assertFalse(gate.accept(2050000000, 2170000000, 10.07))
        self.assertTrue(gate.accept(2150000000, 2250000000, 10.15))

    def test_stop_and_clock_rollback_fail_closed(self):
        gate = StampedCommandFreshness(.3)
        self.assertFalse(gate.accept(2000000000, 1900000000, 10.0))
        self.assertTrue(gate.accept(2000000000, 2050000000, 10.1))
        gate.revoke(2100000000)
        self.assertFalse(gate.accept(2000000000, 2150000000, 10.2))
        self.assertTrue(gate.accept(2200000000, 2250000000, 10.3))
        self.assertFalse(gate.fresh(500000000, 10.4))
        self.assertFalse(gate.accept(2200000000, 510000000, 10.5))


if __name__ == '__main__':
    unittest.main()
