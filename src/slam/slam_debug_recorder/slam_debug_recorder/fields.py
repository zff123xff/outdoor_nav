"""Column contracts and message -> CSV field helpers.

This module intentionally has no ROS imports so the field mapping and CSV
formatting rules can be unit tested without a ROS graph, a robot or a bag.
"""

from __future__ import annotations

import math


# Column order is part of the Task 8 contract (docs/debug_record.md). Do not
# reorder existing columns; append new ones at the end and bump the docs.
DEGENERACY_HEADER = [
    'stamp', 'valid', 'effective_points', 'residual_mean',
    'lambda0_n', 'lambda1_n', 'lambda2_n', 'lambda_ratio',
    'weak_dir_body_x', 'weak_dir_body_y', 'weak_dir_body_z',
    'ground_dominant', 'level', 'confidence',
]

TIME_SYNC_HEADER = [
    'stamp', 'sport_header_stamp', 'sport_received_stamp',
    'header_minus_received', 'query_time', 'query_diff', 'timeout',
    'ptp_offset',
]

ZUPT_HEADER = [
    'stamp', 'zupt_active', 'v_body_norm', 'yaw_speed', 'gyro_var',
]

GATING_HEADER = [
    'stamp',
    'p_vel_x', 'p_vel_y', 'p_vel_z',
    'sport_vel_b_x', 'sport_vel_b_y', 'sport_vel_b_z',
    'lio_vel_b_x', 'lio_vel_b_y', 'lio_vel_b_z',
    'innov_norm', 'gate_result',
    'cov_used_xx', 'cov_used_yy', 'cov_used_zz',
    'source',
    # v1.2 continuous geometric-spectrum weights (appended at the end).
    'w_lidar_0', 'w_lidar_1', 'w_lidar_2',
    'w_sport_0', 'w_sport_1', 'w_sport_2',
    'c_pvel',
]

ODOM_HEADER = [
    'stamp',
    'pos_x', 'pos_y', 'pos_z',
    'vel_x', 'vel_y', 'vel_z',
    'p_vel_xx', 'p_vel_yy', 'p_vel_zz',
]

CSV_HEADERS = {
    'degeneracy': DEGENERACY_HEADER,
    'time_sync': TIME_SYNC_HEADER,
    'zupt': ZUPT_HEADER,
    'gating': GATING_HEADER,
    'odom': ODOM_HEADER,
}

# gating.csv `source` values. GATE_SKIP always expands to a skip_* reason so a
# replay can tell "not applicable" (none) from "rejected" (skip_*).
_GATE_SOURCE = {
    0: 'none',
    1: 'zupt',
    2: 'sport_vel',
    3: 'nonholo',
}
_SKIP_SOURCE = {
    0: 'skip_unknown',
    1: 'skip_timeout',
    2: 'skip_innov',
    3: 'skip_no_degen',
    4: 'skip_invalid_state',
}


def gating_source(gate_result, skip_reason):
    """Map (gate_result, skip_reason) to the gating.csv `source` column."""
    try:
        gate = int(gate_result)
    except (TypeError, ValueError):
        gate = 0
    if gate == 4:
        try:
            reason = int(skip_reason)
        except (TypeError, ValueError):
            reason = 0
        return _SKIP_SOURCE.get(reason, 'skip_unknown')
    return _GATE_SOURCE.get(gate, 'none')


def stamp_seconds(stamp):
    """Convert a ROS/unitree timestamp-like object to float seconds.

    Accepts builtin_interfaces/Time (`sec`, `nanosec`), unitree_go/TimeSpec
    (`sec`, `nanosec`), legacy ROS 1-style (`sec`, `nsec`) and plain numbers.
    Returns None when the value is missing or not convertible.
    """
    if stamp is None:
        return None
    if isinstance(stamp, bool):
        return None
    if isinstance(stamp, (int, float)):
        value = float(stamp)
        return value if math.isfinite(value) else None
    sec = getattr(stamp, 'sec', None)
    if sec is None:
        return None
    nsec = getattr(stamp, 'nanosec', None)
    if nsec is None:
        nsec = getattr(stamp, 'nsec', None)
    try:
        value = float(sec) + float(nsec or 0) * 1e-9
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def norm3(values):
    """L2 norm of a 3-element sequence; None if the input is unusable."""
    if values is None:
        return None
    try:
        x, y, z = float(values[0]), float(values[1]), float(values[2])
    except (TypeError, ValueError, IndexError):
        return None
    value = math.sqrt(x * x + y * y + z * z)
    return value if math.isfinite(value) else None


def at(values, index):
    """Safe sequence indexing for message arrays; None when unavailable."""
    if values is None:
        return None
    try:
        return values[index]
    except (TypeError, IndexError):
        return None
