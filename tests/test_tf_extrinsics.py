import importlib.util
import math
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / 'src/robot_launch/robot_launch/bringup/tf_extrinsics.py'
SPEC = importlib.util.spec_from_file_location('tf_extrinsics_under_test', MODULE_PATH)
tf_extrinsics = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(tf_extrinsics)


def test_fast_lio_gets_inverse_of_livox_to_imu_se3(tmp_path):
    config = {
        'lidar_mount': {'ros__parameters': {
            'xyz': [0.18, 0.0, 0.53], 'rpy': [0.0, math.pi / 10.0, 0.0]}},
        'lidar_imu_mount': {'ros__parameters': {
            'xyz': [0.2, -0.1, 0.05], 'rpy': [0.1, -0.2, 0.3]}},
    }
    path = tmp_path / 'mounts.yaml'
    path.write_text(yaml.safe_dump(config), encoding='utf-8')

    mounts = tf_extrinsics.read_mounts(str(path), 'robot_1')

    rpy = config['lidar_imu_mount']['ros__parameters']['rpy']
    rotation = tf_extrinsics._rotation(rpy)
    translation = config['lidar_imu_mount']['ros__parameters']['xyz']
    fastlio_rotation = [mounts['fastlio_extrinsic_R'][i:i + 3]
                        for i in range(0, 9, 3)]
    fastlio_translation = mounts['fastlio_extrinsic_T']

    for row in range(3):
        for col in range(3):
            product = sum(rotation[row][k] * fastlio_rotation[k][col]
                          for k in range(3))
            assert product == pytest.approx(float(row == col), abs=1e-12)
    translated = [sum(rotation[row][k] * fastlio_translation[k]
                      for k in range(3)) + translation[row]
                  for row in range(3)]
    assert translated == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)


def test_existing_livox_imu_installation_translation_is_retained():
    path = ROOT / 'src/robot_launch/config/go2w_nav2.yaml'
    mounts = tf_extrinsics.read_mounts(str(path), 'robot_1')
    assert mounts['lidar_xyz'] == pytest.approx([0.18, 0.0, 0.70])
    assert mounts['lidar_rpy'] == pytest.approx([0.0, 0.3141592653589793, 0.0])
    assert mounts['fastlio_extrinsic_T'] == pytest.approx([-0.011, -0.02329, 0.04412])


def test_base_imu_composed_from_mounts():
    path = ROOT / 'src/robot_launch/config/go2w_nav2.yaml'
    m = tf_extrinsics.read_mounts(str(path), 'robot_1')
    r = tf_extrinsics._rotation(m['lidar_rpy'])
    assert m['base_imu_T'] == pytest.approx([
        m['lidar_xyz'][i] + sum(r[i][j]*m['imu_xyz'][j] for j in range(3))
        for i in range(3)])
    assert m['base_imu_R'] == pytest.approx([v for row in r for v in row])
