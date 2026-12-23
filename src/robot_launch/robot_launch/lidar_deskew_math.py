"""Vectorized scan-end motion compensation, independent of ROS."""
import numpy as np


def normalize(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    if not np.all(np.isfinite(q)) or np.any(n < 1e-9):
        raise ValueError("invalid quaternion")
    return q / n


def rotate(q, v):
    u = q[..., :3]
    t = 2 * np.cross(u, v)
    return v + q[..., 3:4] * t + np.cross(u, t)


def inverse(q):
    return q * np.array([-1., -1., -1., 1.])


def interpolate(times, positions, quaternions, query, max_gap):
    if len(times) < 2 or np.any(query < times[0]) or np.any(query > times[-1]):
        raise ValueError("odometry does not bracket scan")
    i = np.clip(np.searchsorted(times, query, side='right') - 1, 0, len(times)-2)
    gap = times[i+1] - times[i]
    if np.any(gap <= 0) or np.any(gap > max_gap):
        raise ValueError("odometry gap too large")
    f = ((query - times[i]) / gap)[:, None]
    a, b = quaternions[i], quaternions[i+1]
    dot = np.sum(a*b, axis=1, keepdims=True)
    b = np.where(dot < 0, -b, b)
    dot = np.clip(np.abs(dot), 0, 1)
    angle = np.arccos(dot)
    sin_angle = np.sin(angle)
    safe = np.where(sin_angle < 1e-8, 1., sin_angle)
    q = np.where(sin_angle < 1e-8, (1-f)*a+f*b,
                 np.sin((1-f)*angle)/safe*a + np.sin(f*angle)/safe*b)
    return positions[i] + f*(positions[i+1]-positions[i]), normalize(q)


def compensate(points, point_times, times, positions, quaternions,
               lidar_translation, lidar_rotation, max_gap):
    """T_Lend_O * T_O_B(t) * T_B_L * p(t). Times in seconds."""
    p, q = interpolate(times, positions, quaternions, point_times, max_gap)
    pe, qe = interpolate(times, positions, quaternions,
                         np.array([point_times.max()]), max_gap)
    base_points = rotate(lidar_rotation, points) + lidar_translation
    world = rotate(q, base_points) + p
    end_base = rotate(inverse(qe), world-pe)
    return rotate(inverse(lidar_rotation), end_base-lidar_translation)
