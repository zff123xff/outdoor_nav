"""Admission window for a discontinuous FCU position estimate (no ROS dependency)."""
import math


def horizontal_distance_m(a, b):
    """XY distance in metres; height is deliberately not an admission condition."""
    return math.hypot(float(a[0])-float(b[0]), float(a[1])-float(b[1]))


class PositionJumpRecovery:
    """Require fresh post-reset horizontal agreement; invalid observations restart the window."""

    def __init__(self, stable_s=1., max_check_gap_s=.3, max_distance_m=2.):
        self.stable_s = stable_s
        self.max_check_gap_s = max_check_gap_s
        self.max_distance_m = max_distance_m
        self.active = False
        self.stamp_ns = 0
        self.stable_since = None
        self.last_check = None

    def begin(self, stamp_ns):
        self.active = True
        self.stamp_ns = stamp_ns
        self.stable_since = self.last_check = None

    def stable_duration(self, now):
        return 0. if self.stable_since is None else max(0., now-self.stable_since)

    def update(self, now, healthy, odom_stamp, preview_stamp, estimator_stamp, horizontal_distance):
        if not self.active:
            return healthy
        valid = (healthy and min(odom_stamp, preview_stamp, estimator_stamp) > self.stamp_ns
                 and math.isfinite(horizontal_distance) and 0. <= horizontal_distance < self.max_distance_m)
        if not valid:
            self.stable_since = self.last_check = None
            return False
        if self.last_check is None or not 0. <= now-self.last_check <= self.max_check_gap_s:
            self.stable_since = now
        self.last_check = now
        if self.stable_duration(now) < self.stable_s:
            return False
        self.active = False
        return True
