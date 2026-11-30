import math

import pytest

from co_search_nav.imu_diagnostics import gravity_compensated_acceleration


def test_stationary_tilted_imu_has_zero_truth_world_acceleration():
    pitch = math.radians(18)
    # A stationary, nose-up IMU measures the inverse-rotated upward force.
    measured = (-9.8*math.sin(pitch), 0.0, 9.8*math.cos(pitch))
    orientation = (0.0, math.sin(pitch/2), 0.0, math.cos(pitch/2))
    result = gravity_compensated_acceleration(measured, orientation)
    assert result == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_invalid_orientation_is_not_treated_as_truth():
    assert gravity_compensated_acceleration((0, 0, 9.8), (0, 0, 0, 0)) is None
