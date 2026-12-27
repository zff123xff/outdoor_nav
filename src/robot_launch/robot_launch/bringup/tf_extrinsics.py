"""Read the physical sensor mounts shared by TF and FAST-LIO."""

import math

import yaml


def _section(data, namespace, name):
    key = f'/{namespace}/{name}' if namespace else name
    value = data.get(key, data.get(f'/**/{name}', data.get(name, {})))
    if not isinstance(value, dict):
        raise RuntimeError(f'{name} must be a YAML mapping')
    parameters = value.get('ros__parameters', {})
    if not isinstance(parameters, dict):
        raise RuntimeError(f'{name}.ros__parameters must be a YAML mapping')
    return parameters


def _vector(values, name, length):
    if not isinstance(values, list) or len(values) != length:
        raise RuntimeError(f'{name} must contain {length} numbers')
    result = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise RuntimeError(f'{name} must contain finite numbers')
        result.append(float(value))
    return result


def _rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _inverse(rotation, translation):
    inverse_rotation = [[rotation[j][i] for j in range(3)] for i in range(3)]
    inverse_translation = [
        -sum(inverse_rotation[i][j] * translation[j] for j in range(3))
        for i in range(3)
    ]
    return inverse_rotation, inverse_translation


def _rpy_from_rotation(rotation):
    pitch = math.asin(max(-1.0, min(1.0, -rotation[2][0])))
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(rotation[2][1], rotation[2][2])
        yaw = math.atan2(rotation[1][0], rotation[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-rotation[0][1], rotation[1][1])
    return [roll, pitch, yaw]



def read_lio_velocity_parameters(path, namespace):
    """Read only the auxiliary bridge's settings from the shared YAML.

    The navigation YAML contains YAML anchors/aliases used to avoid
    duplicating controller settings. PyYAML resolves those correctly, but
    passing the entire file to rclpy as --params-file fails because the ROS
    parameter parser does not support YAML aliasing. Extract the small bridge
    section here and pass it as an in-memory parameter dictionary instead.
    """
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    parameters = _section(data, namespace, 'lio_velocity_bridge')
    reference = _vector(
        parameters.get('base_reference_xyz', [0.0, 0.0, 0.0]),
        'lio_velocity_bridge.base_reference_xyz', 3)
    result = {'base_reference_xyz': reference}
    if 'ev_pose_stddev' in parameters:
        result['ev_pose_stddev'] = _vector(
            parameters['ev_pose_stddev'], 'lio_velocity_bridge.ev_pose_stddev', 6)
    for key in ('ev_drift_mps', 'ev_recovery_s'):
        if key in parameters:
            result[key] = _vector([parameters[key]], 'lio_velocity_bridge.' + key, 1)[0]
    return result

def read_mounts(path, namespace):
    """Return TF mounts and FAST-LIO's inverse-convention LiDAR extrinsic.

    TF uses T_livox_imu (parent livox, child IMU). FAST-LIO's state update
    uses p_imu = R_imu_livox * p_livox + t_imu_livox, which is its inverse.
    """
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    lidar = _section(data, namespace, 'lidar_mount')
    imu = _section(data, namespace, 'lidar_imu_mount')
    lidar_xyz = _vector(lidar.get('xyz'), 'lidar_mount.xyz', 3)
    lidar_rpy = _vector(lidar.get('rpy'), 'lidar_mount.rpy', 3)
    imu_xyz = _vector(imu.get('xyz'), 'lidar_imu_mount.xyz', 3)
    imu_rpy = _vector(imu.get('rpy'), 'lidar_imu_mount.rpy', 3)
    imu_rotation = _rotation(imu_rpy)  # T_livox_imu
    fastlio_rotation, fastlio_translation = _inverse(imu_rotation, imu_xyz)
    lidar_rotation = _rotation(lidar_rpy)
    base_imu_rotation = [
        [sum(lidar_rotation[i][k] * imu_rotation[k][j] for k in range(3))
         for j in range(3)] for i in range(3)]
    base_imu_translation = [
        lidar_xyz[i] + sum(lidar_rotation[i][k] * imu_xyz[k] for k in range(3))
        for i in range(3)]
    return {
        'lidar_xyz': lidar_xyz,
        'lidar_rpy': lidar_rpy,
        'imu_xyz': imu_xyz,
        'imu_rpy': imu_rpy,
        'fastlio_extrinsic_T': fastlio_translation,
        'fastlio_extrinsic_R': [v for row in fastlio_rotation for v in row],
        'base_imu_T': base_imu_translation,
        'base_imu_R': [v for row in base_imu_rotation for v in row],
    }
