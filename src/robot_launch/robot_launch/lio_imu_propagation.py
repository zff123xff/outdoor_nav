"""Bounded causal IMU propagation from a successful FAST-LIO posterior.

No navigation TF, scan matching, or delayed interpolation between LIO poses.
All times are integer sensor nanoseconds. The seed carries FAST-LIO's actual
gravity, accelerometer normalization and IMU biases.
"""
import math
import numpy as np
from robot_launch.lidar_deskew_math import normalize, rotate


def quat_multiply(a, b):
    return np.r_[a[3]*b[:3] + b[3]*a[:3] + np.cross(a[:3], b[:3]),
                 a[3]*b[3] - a[:3] @ b[:3]]


def matrix_quat(R):
    # Rotation matrix -> xyzw; choose the best-conditioned diagonal branch.
    K = np.array([
        [R[0,0]-R[1,1]-R[2,2], R[0,1]+R[1,0], R[0,2]+R[2,0], R[2,1]-R[1,2]],
        [R[0,1]+R[1,0], R[1,1]-R[0,0]-R[2,2], R[1,2]+R[2,1], R[0,2]-R[2,0]],
        [R[0,2]+R[2,0], R[1,2]+R[2,1], R[2,2]-R[0,0]-R[1,1], R[1,0]-R[0,1]],
        [R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1], np.trace(R)]])
    return normalize(np.linalg.eigh(K)[1][:, -1])


def rotation(q):
    return rotate(np.tile(normalize(q), (3, 1)), np.eye(3)).T


class ImuPropagation:
    MAX_HORIZON_NS = 250_000_000

    def __init__(self, stamp, q, velocity, covariance, ba, bg, gravity,
                 acc, gyro, scale, variances, position=None, pose_covariance=None):
        self.start = self.stamp = stamp
        self.q = normalize(q)
        self.R0 = rotation(self.q)
        self.v = self.R0 @ np.asarray(velocity, dtype=float)
        self.p = np.asarray(position if position is not None else [0., 0., 0.], dtype=float).copy()
        self.pose_cov = np.asarray(pose_covariance if pose_covariance is not None else np.eye(6)*1e6,
                                   dtype=float).reshape(6,6).copy()
        if self.p.shape != (3,) or not np.all(np.isfinite(self.p)) or not np.all(np.isfinite(self.pose_cov)):
            raise ValueError('invalid propagation position/covariance')
        self.ba, self.bg, self.g = map(lambda x: np.asarray(x, dtype=float), (ba, bg, gravity))
        self.acc, self.gyro = np.asarray(acc, dtype=float), np.asarray(gyro, dtype=float)
        self.scale = float(scale)
        self.C = np.asarray(covariance, dtype=float).reshape(6,6)
        self.variances = np.asarray(variances, dtype=float)
        if (not all(np.all(np.isfinite(x)) for x in (self.v,self.ba,self.bg,self.g,
                self.acc,self.gyro,self.C,self.variances,self.scale))
                or not 0 < self.scale < 20 or np.any(self.variances < 0)
                or not np.allclose(self.C, self.C.T, atol=1e-7)
                or np.linalg.eigvalsh(self.C).min() < -1e-8):
            raise ValueError('invalid propagation seed')
        self.max_specific_force = np.linalg.norm(self.acc*self.scale-self.ba)

    def advance(self, stamp, acc, gyro):
        dt_ns = stamp - self.stamp
        if dt_ns <= 0:
            raise ValueError('IMU stamp must increase')
        if stamp-self.start > self.MAX_HORIZON_NS:
            raise ValueError('LIO posterior too old')
        acc, gyro = np.asarray(acc, dtype=float), np.asarray(gyro, dtype=float)
        if not np.all(np.isfinite(acc)) or not np.all(np.isfinite(gyro)):
            raise ValueError('nonfinite IMU')
        dt = dt_ns*1e-9
        dtheta = (0.5*(self.gyro+gyro)-self.bg)*dt
        angle = np.linalg.norm(dtheta)
        if angle > .15:
            raise ValueError('IMU angular increment outside trial bounds')
        dq = np.r_[dtheta*(math.sin(angle/2)/angle if angle > 1e-12 else .5),
                   math.cos(angle/2)]
        q1 = normalize(quat_multiply(self.q, dq))
        a0 = self.acc*self.scale-self.ba
        a1 = acc*self.scale-self.ba
        # Integrate acceleration in the gravity-aligned LIO world, not IMU axes.
        prev_v = self.v.copy()
        self.v += (0.5*(rotate(self.q,a0)+rotate(q1,a1))+self.g)*dt
        self.p += 0.5*(prev_v+self.v)*dt
        self.max_specific_force = max(self.max_specific_force, np.linalg.norm(a1))
        self.q, self.acc, self.gyro, self.stamp = q1, acc, gyro, stamp

    def _acceleration_sigma(self, t):
        attitude, acc_bias, gyro_bias, gravity = self.variances
        return (math.sqrt(acc_bias) + math.sqrt(gravity)
                + self.max_specific_force * (math.sqrt(attitude) + t*math.sqrt(gyro_bias))
                + .5)

    def propagated_pose_covariance(self):
        # Recompute from the immutable scan posterior. Replaying buffered IMU
        # or polling this function twice must not integrate uncertainty twice.
        t = (self.stamp - self.start)*1e-9
        C = self.pose_cov.copy()
        C[:3, :3] += t*t * (self.R0 @ self.C[:3, :3] @ self.R0.T)
        C[:3, :3] += np.eye(3) * (.5*t*t*self._acceleration_sigma(t))**2
        C[3:, 3:] += np.eye(3) * (self.variances[2]*t*t + .01*t)
        return C

    def observation(self):
        R = rotation(self.q)
        T = R.T @ self.R0
        J = np.eye(6)
        J[:3,:3] = T
        C = J @ self.C @ J.T
        t = (self.stamp-self.start)*1e-9
        gyro_bias = self.variances[2]
        sigma_a = self._acceleration_sigma(t)
        sigma_v = t*sigma_a + np.linalg.norm(self.v)*t*math.sqrt(gyro_bias)
        C[:3,:3] += np.eye(3)*(sigma_v*sigma_v + .01*t)
        C[3:,3:] += np.eye(3)*(.01*t)
        return self.q, R.T@self.v, self.gyro-self.bg, C
