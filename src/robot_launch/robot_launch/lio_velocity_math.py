"""Body-frame LIO velocity observation math; independent of GPS heading."""
import numpy as np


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


def velocity_base_with_covariance(v, omega, covariance, R_base_imu,
                                  t_base_imu, t_base_reference):
    """Return base-FLU reference-point velocity and propagated covariance."""
    twist = np.r_[v, omega]
    C = np.asarray(covariance, dtype=float).reshape(6, 6)
    if not np.all(np.isfinite(twist)) or not np.all(np.isfinite(C)):
        raise ValueError("nonfinite twist or covariance")
    if not np.allclose(C, C.T, atol=1e-7) or np.linalg.eigvalsh(C).min() < -1e-8:
        raise ValueError("invalid covariance")
    J = R_base_imu @ reference_velocity_jacobian(
        R_base_imu, t_base_imu, t_base_reference)
    velocity = J @ twist
    speed_covariance = J @ C @ J.T
    eigenvalues = np.linalg.eigvalsh(speed_covariance)
    if eigenvalues.max() > 0.30**2 or np.trace(speed_covariance) <= 0:
        raise ValueError("untrusted speed covariance")
    if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(speed_covariance)):
        raise ValueError("nonfinite base velocity observation")
    return velocity, speed_covariance
