"""Finite-difference checks for the TF/ROS covariance Jacobians."""
import math
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def exp_so3(v):
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3) + skew(v)
    axis = v / angle
    k = skew(axis)
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def log_so3(rotation):
    angle = math.acos(float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0)))
    if angle < 1e-9:
        return 0.5 * np.array([
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ])
    return angle / (2.0 * math.sin(angle)) * np.array([
        rotation[2, 1] - rotation[1, 2],
        rotation[0, 2] - rotation[2, 0],
        rotation[1, 0] - rotation[0, 1],
    ])


def central_jacobian(function, state, epsilon=1e-6):
    state = np.asarray(state, dtype=float)
    baseline = np.asarray(function(state))
    result = np.zeros((baseline.size, state.size))
    for index in range(state.size):
        delta = np.zeros_like(state)
        delta[index] = epsilon
        result[:, index] = (function(state + delta) - function(state - delta)) / (2.0 * epsilon)
    return result


def correlated_covariance(size, seed):
    rng = np.random.default_rng(seed)
    factor = rng.normal(size=(size, size))
    factor[np.triu_indices(size, 1)] *= 0.4
    return factor @ factor.T + 0.03 * np.eye(size)


def rotation_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def compose(left, right):
    return left[0] @ right[0], left[1] + left[0] @ right[1]


def assert_covariance_valid(covariance):
    assert np.allclose(covariance, covariance.T, atol=1e-11)
    assert np.linalg.eigvalsh(covariance).min() >= -1e-10
    assert np.max(np.abs(covariance[:3, 3:])) > 1e-4, "cross covariance was lost"


def test_fastlio_pose_right_rotation_and_full_cross_covariance():
    rotation = exp_so3(np.array([0.37, -0.29, 0.81]))
    covariance = correlated_covariance(6, 17)

    def pose_error(delta):
        perturbed = rotation @ exp_so3(delta[3:])
        return np.r_[delta[:3], log_so3(perturbed @ rotation.T)]

    numeric = central_jacobian(pose_error, np.zeros(6))
    analytic = np.eye(6)
    analytic[3:, 3:] = rotation
    assert np.allclose(numeric, analytic, atol=2e-8)
    converted = analytic @ covariance @ analytic.T
    assert_covariance_valid(converted)
    assert np.allclose(converted[:3, 3:], covariance[:3, 3:] @ rotation.T, atol=1e-10)


def test_fastlio_twist_velocity_attitude_bias_and_measurement_noise():
    rotation = exp_so3(np.array([-0.42, 0.23, 0.64]))
    velocity_odom = np.array([1.3, -0.7, 0.42])
    gyro = np.array([0.14, -0.09, 0.32])
    bias = np.array([0.02, 0.01, -0.04])
    velocity_imu = rotation.T @ velocity_odom
    covariance = correlated_covariance(9, 23)

    def twist(state):
        dtheta, dvelocity, dbias = state[:3], state[3:6], state[6:9]
        changed_rotation = rotation @ exp_so3(dtheta)
        return np.r_[changed_rotation.T @ (velocity_odom + dvelocity), gyro - (bias + dbias)]

    numeric = central_jacobian(twist, np.zeros(9))
    analytic = np.zeros((6, 9))
    analytic[:3, :3] = skew(velocity_imu)
    analytic[:3, 3:6] = rotation.T
    analytic[3:, 6:9] = -np.eye(3)
    assert np.allclose(numeric, analytic, atol=3e-8)
    measurement_noise = 0.015 * np.eye(3)
    converted = analytic @ covariance @ analytic.T
    converted[3:, 3:] += measurement_noise
    assert_covariance_valid(converted)


def test_bridge_pose_and_twist_nonzero_lever_arm_jacobians():
    rotation_odom_imu = exp_so3(np.array([0.31, 0.22, -0.47]))
    position_odom_imu = np.array([2.4, -1.2, 0.8])
    rotation_base_imu = exp_so3(np.array([-0.12, 0.34, 0.19]))
    imu_origin_in_base = np.array([0.28, -0.09, 0.41])
    base_origin_in_imu = -rotation_base_imu.T @ imu_origin_in_base

    def base_pose_error(delta):
        changed_rotation = exp_so3(delta[3:]) @ rotation_odom_imu
        changed_position = position_odom_imu + delta[:3]
        base_position = changed_position + changed_rotation @ base_origin_in_imu
        base_rotation = changed_rotation @ rotation_base_imu.T
        nominal_base_position = position_odom_imu + rotation_odom_imu @ base_origin_in_imu
        nominal_base_rotation = rotation_odom_imu @ rotation_base_imu.T
        return np.r_[base_position - nominal_base_position,
                     log_so3(base_rotation @ nominal_base_rotation.T)]

    numeric_pose = central_jacobian(base_pose_error, np.zeros(6))
    base_origin_in_odom = rotation_odom_imu @ base_origin_in_imu
    analytic_pose = np.eye(6)
    analytic_pose[:3, 3:] = -skew(base_origin_in_odom)
    assert np.allclose(numeric_pose, analytic_pose, atol=3e-8)
    pose_covariance = analytic_pose @ correlated_covariance(6, 37) @ analytic_pose.T
    assert_covariance_valid(pose_covariance)

    def base_twist(state):
        velocity_imu, omega_imu = state[:3], state[3:]
        omega_base = rotation_base_imu @ omega_imu
        velocity_base = rotation_base_imu @ velocity_imu - np.cross(omega_base, imu_origin_in_base)
        return np.r_[velocity_base, omega_base]

    numeric_twist = central_jacobian(base_twist, np.zeros(6))
    analytic_twist = np.zeros((6, 6))
    analytic_twist[:3, :3] = rotation_base_imu
    analytic_twist[3:, 3:] = rotation_base_imu
    analytic_twist[:3, 3:] = skew(imu_origin_in_base) @ rotation_base_imu
    assert np.allclose(numeric_twist, analytic_twist, atol=3e-8)
    twist_covariance = analytic_twist @ correlated_covariance(6, 41) @ analytic_twist.T
    assert_covariance_valid(twist_covariance)


def test_production_paths_apply_the_checked_jacobians():
    fastlio = (ROOT / 'src/external_pkg/slam/LIO/FAST_LIO/src/laserMapping.cpp').read_text()
    bridge = (ROOT / 'src/navigation2/nav2_input_bridge/src/input_bridge_node.cpp').read_text()
    assert 'pose_jacobian.block<3, 3>(3, 3) = R_odom_imu' in fastlio
    assert 'twist_jacobian.block<3, 3>(0, 3)' in fastlio
    assert 'twist_jacobian.block<3, 3>(0, 12) = R_odom_imu.transpose()' in fastlio
    assert 'twist_jacobian.block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity()' in fastlio
    assert 'gyr_cov' in fastlio and 'eigenvalues().cwiseMax(0.0)' in fastlio
    assert 'result[row * 6 + col + 3] = -lever[row * 3 + col]' in bridge
    assert 'lever[row * 3 + k] * rotation[k * 3 + col]' in bridge
    assert 'project_positive_semidefinite' in bridge
    assert 'symmetric_or_unknown_covariance' in bridge


def test_new_map_origin_is_gravity_aligned_and_anchored_at_base():
    mounts = compose(
        (rotation_rpy(0.03, 0.29, 0.22), np.array([0.18, -0.02, 0.53])),
        (rotation_rpy(-0.02, -0.05, 0.17), np.array([0.011, 0.023, -0.044])),
    )
    for base_rpy, base_position in (
        ((0.0, 0.0, 0.82), np.array([2.1, -1.4, 0.35])),
        ((0.19, -0.24, 1.13), np.array([-3.2, 4.4, 1.6])),
    ):
        odom_base = (rotation_rpy(*base_rpy), base_position)
        odom_imu = compose(odom_base, mounts)
        # Reconstruct base pose from IMU state and the complete static mount.
        imu_base = (mounts[0].T, -mounts[0].T @ mounts[1])
        reconstructed_base = compose(odom_imu, imu_base)
        assert np.allclose(reconstructed_base[0], odom_base[0], atol=1e-12)
        assert np.allclose(reconstructed_base[1], odom_base[1], atol=1e-12)
        forward = reconstructed_base[0][:, 0]
        yaw = math.atan2(forward[1], forward[0])
        map_odom_rotation = rotation_rpy(0.0, 0.0, -yaw)
        map_odom_translation = -map_odom_rotation @ reconstructed_base[1]
        map_base = compose((map_odom_rotation, map_odom_translation), reconstructed_base)
        assert np.allclose(map_base[1], np.zeros(3), atol=1e-12)
        aligned_forward = map_odom_rotation @ forward
        assert abs(aligned_forward[1]) < 1e-12 and aligned_forward[0] > 0.0
        assert np.allclose(map_odom_rotation[:, 2], np.array([0.0, 0.0, 1.0]), atol=1e-12)
        ground = np.array([[0.0, 0.0, 0.0], [3.0, 2.0, 0.0], [-1.0, 4.0, 0.0]])
        mapped_ground_z = (map_odom_rotation @ ground.T + map_odom_translation[:, None])[2]
        assert np.max(mapped_ground_z) - np.min(mapped_ground_z) < 1e-12

    backend = (ROOT / 'src/external_pkg/slam/LIO/lio_backend/src/backend_node.cpp').read_text()
    start = backend.index('void initialize_new_map_origin(')
    end = backend.index('\n  void create_cloud_subscription()', start)
    initializer = backend[start:end]
    assert 'odom_imu * base_from_imu_.inverse()' in initializer
    assert 'odom_base.linear().col(0)' in initializer
    assert 'AngleAxisd(-yaw, Eigen::Vector3d::UnitZ())' in initializer
    assert 'map_from_odom.translation() = -map_from_odom.linear() * odom_base.translation()' in initializer
