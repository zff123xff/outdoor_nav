"""Independent LIO velocity observation math (no ROS or FCU estimates)."""
import math
import numpy as np
from robot_launch.lidar_deskew_math import normalize, rotate


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_enu(raw_cdeg, fix_type):
    # MAVLink yaw: 0 unavailable, 65535 unavailable, 36000 true north.
    if fix_type < 3 or not 1 <= raw_cdeg <= 36000:
        raise ValueError("invalid GPS yaw")
    return wrap(math.pi / 2 - math.radians(raw_cdeg / 100.0))


def rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def reference_velocity_jacobian(R_base_imu, t_base_imu, t_base_reference):
    """IMU-frame linear/angular twist -> IMU-frame reference-point velocity."""
    lever = R_base_imu.T @ (t_base_reference - t_base_imu)
    return np.hstack((np.eye(3), -skew(lever)))


def velocity_base(v, omega, R_base_imu, t_base_imu, t_base_reference):
    """Reference-point velocity in base FLU, independent of world heading."""
    twist = np.r_[v, omega]
    if not np.all(np.isfinite(twist)):
        raise ValueError("nonfinite twist")
    J = reference_velocity_jacobian(R_base_imu, t_base_imu, t_base_reference)
    velocity = R_base_imu @ J @ twist
    if not np.all(np.isfinite(velocity)):
        raise ValueError("nonfinite base velocity")
    return velocity


def velocity_local(q, v, omega, covariance, R_base_imu, t_base_imu, t_base_reference):
    """Return LIO-world velocity at reference, covariance, and base heading.

    Twist input is IMU FLU in its own axes; reference offset is in base FLU.
    Preserve the linear/angular cross covariance for the lever-arm conversion.
    """
    q = normalize(np.asarray(q, dtype=float))
    R_local_imu = rotate(np.tile(q, (3, 1)), np.eye(3)).T
    R_local_base = R_local_imu @ R_base_imu.T
    J = R_local_imu @ reference_velocity_jacobian(R_base_imu, t_base_imu, t_base_reference)
    twist = np.r_[v, omega]
    C = np.asarray(covariance, dtype=float).reshape(6, 6)
    if not np.all(np.isfinite(twist)) or not np.all(np.isfinite(C)):
        raise ValueError("nonfinite twist")
    if not np.allclose(C, C.T, atol=1e-7) or np.linalg.eigvalsh(C).min() < -1e-8:
        raise ValueError("invalid covariance")
    speed_cov = J @ C @ J.T
    if np.linalg.eigvalsh(speed_cov).max() > 0.30**2 or np.trace(speed_cov) <= 0:
        raise ValueError("untrusted speed covariance")
    heading = math.atan2(R_local_base[1, 0], R_local_base[0, 0])
    return J @ twist, speed_cov, heading


class HeadingAlignment:
    """Fixed alignment acquired from distinct stationary GPS heading samples."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.offset = None
        self.samples = []
        self.last_stamp = None

    def update(self, stamp, gps_heading, local_heading, stationary):
        delta = wrap(gps_heading - local_heading)
        if self.offset is not None:
            if abs(wrap(delta - self.offset)) > math.radians(12):
                self.reset()
                raise ValueError("LIO/GPS heading disagreement")
            return self.offset
        if not stationary:
            self.reset()
            return None
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return None
        self.last_stamp = stamp
        if self.samples and abs(wrap(delta - self.samples[0][1])) > math.radians(5):
            self.samples.clear()
        self.samples.append((stamp, delta))
        self.samples = self.samples[-10:]
        if len(self.samples) >= 5 and stamp - self.samples[0][0] >= 0.5:
            self.offset = math.atan2(sum(math.sin(x[1]) for x in self.samples),
                                     sum(math.cos(x[1]) for x in self.samples))
        return self.offset
