"""Independent gravity check using the simulator IMU's world orientation."""

import math


def gravity_compensated_acceleration(acc_xyz, orientation_xyzw, gravity_mps2=9.8):
    """Rotate body-frame specific force to ENU and subtract world gravity.

    Returns None when the orientation is invalid. This is diagnostic only;
    it does not feed FAST-LIO or navigation.
    """
    values = (*acc_xyz, *orientation_xyzw)
    if not all(math.isfinite(value) for value in values):
        return None
    qx, qy, qz, qw = orientation_xyzw
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if norm < 1e-6:
        return None
    qx, qy, qz, qw = (value/norm for value in (qx, qy, qz, qw))
    ax, ay, az = acc_xyz
    # q * [0, a] * q^-1, expanded to avoid an optional geometry dependency.
    tx = 2.0*(qy*az - qz*ay)
    ty = 2.0*(qz*ax - qx*az)
    tz = 2.0*(qx*ay - qy*ax)
    wx = ax + qw*tx + qy*tz - qz*ty
    wy = ay + qw*ty + qz*tx - qx*tz
    wz = az + qw*tz + qx*ty - qy*tx
    return (wx, wy, wz - gravity_mps2)
