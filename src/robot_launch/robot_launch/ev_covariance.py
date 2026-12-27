"""Uncertainty of the EV reference point, independent of ROS and PX4 settings."""
from dataclasses import dataclass

import numpy as np

from robot_launch.lio_velocity_math import skew


def checked_covariance(values, *, positive=False):
    C = np.asarray(values, dtype=float).reshape(6, 6)
    if not np.isfinite(C).all() or not np.allclose(C, C.T, rtol=1e-7, atol=1e-10):
        raise ValueError("invalid pose covariance")
    C = .5 * (C + C.T)
    minimum = np.linalg.eigvalsh(C)[0]
    if minimum < -1e-8 or (positive and minimum <= 0.):
        raise ValueError("unusable pose covariance")
    return C


def rotate_anchor_covariance(values, R):
    # Errors are expressed at the IMU, so changing the parent origin does
    # not introduce a lever arm. Rotate the cross blocks as well.
    J = np.kron(np.eye(2), R)
    return J @ checked_covariance(values, positive=True) @ J.T


@dataclass(frozen=True)
class PositionLease:
    rotation: np.ndarray
    translation: np.ndarray
    anchor_lio: np.ndarray
    covariance_enu: np.ndarray
    observation_ns: int
    deadline_ns: int
    monotonic_deadline: float

    def active(self, sample_ns, now_ns, mono):
        return (self.observation_ns <= sample_ns <= now_ns < self.deadline_ns
                and mono < self.monotonic_deadline)


def reference_covariance(lease, local_cov, imu_lio, lever_lio, sample_ns,
                         floor_variance, drift_mps):
    """Engineering inflation, not an independent second LIO measurement.

    The NDT term models registration uncertainty only. Its pivot is the IMU
    at the matched scan. The local posterior is counted once at today's IMU.
    """
    age = (sample_ns - lease.observation_ns) * 1e-9
    if age < 0:
        raise ValueError("correction newer than sample")
    R = lease.rotation
    J = np.kron(np.eye(2), R)
    J[:3, 3:] = -R @ skew(lever_lio)
    C = J @ checked_covariance(local_cov) @ J.T
    shift = R @ (imu_lio + lever_lio - lease.anchor_lio)
    A = np.eye(6)
    A[:3, 3:] = -skew(shift)
    C += A @ lease.covariance_enu @ A.T
    C += np.diag(floor_variance)
    # Residual drift since the last actual global fix, not since its heartbeat.
    C[:3, :3] += np.eye(3) * (drift_mps * age)**2
    if not np.isfinite(C).all() or np.max(np.abs(C)) > np.finfo(np.float32).max:
        raise ValueError("unrepresentable MAVLink covariance")
    return .5 * (C + C.T)


def recover_position_weight(current, previous, dt, recovery_s):
    """Allow immediate variance growth. Restore trust gradually in ENU.

    Retain only the positive part of the previous position uncertainty
    excess. Adding a PSD block cannot reduce today's predicted uncertainty
    or invalidate existing pose cross terms.
    """
    values, axes = np.linalg.eigh(previous[:3, :3] - current[:3, :3])
    excess = np.maximum(values, 0.) * np.exp(-dt / recovery_s)
    result = current.copy()
    result[:3, :3] += (axes * excess) @ axes.T
    return result
