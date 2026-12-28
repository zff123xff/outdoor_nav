"""Rigid map/ENU/LIO transforms used by the continuous navigation session."""
import numpy as np
from robot_launch.lio_imu_propagation import rotation, matrix_quat

def map_from_enu(values):
    x,y,z,yaw = map(float, values)
    if not np.all(np.isfinite([x,y,z,yaw])):
        raise ValueError('Nonfinite map reference')
    c,s = np.cos(yaw),np.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]]), np.array([x,y,z])

def inverse(R,t):
    return R.T, -R.T @ t

def compose(a,b):
    R,t = a
    S,u = b
    return R@S, R@u+t

def pose_transform(pose):
    p,q = pose.position,pose.orientation
    t = np.array([p.x,p.y,p.z])
    Q = np.array([q.x,q.y,q.z,q.w])
    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(Q)) or abs(np.linalg.norm(Q)-1.)>.01:
        raise ValueError('Invalid rigid pose')
    return rotation(Q),t

def write_pose(pose, transform):
    R,t = transform
    pose.position.x,pose.position.y,pose.position.z = map(float,t)
    q = matrix_quat(R)
    pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w = map(float,q)

def heading_error_deg(R, S):
    """Smallest absolute horizontal heading difference, independent of roll."""
    a, b = R[:2, 0], S[:2, 0]
    if (not np.isfinite([a, b]).all()
            or min(np.linalg.norm(a), np.linalg.norm(b)) < 1e-3):
        return float('inf')
    cross = a[0]*b[1] - a[1]*b[0]
    return float(np.degrees(np.arctan2(abs(cross), np.dot(a, b))))
