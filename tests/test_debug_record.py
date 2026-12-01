"""Workspace-level checks for the Task 8 debug recording system.

These tests stay hardware-free: they exercise the analysis tool with
synthetic CSVs and the shell entry points. The live recorder is covered by
src/slam/slam_debug_recorder/test and by docs/debug_record.md's acceptance
commands on the robot.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
ANALYZE = ROOT / 'tools' / 'analyze_debug.py'
SCRIPT = ROOT / 'scripts' / 'debug_record.sh'


def write_csv(directory, name, header, rows):
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / (name + '.csv')
    with path.open('w', encoding='utf-8', newline='') as stream:
        stream.write(','.join(header) + '\n')
        for row in rows:
            stream.write(','.join(str(value) for value in row) + '\n')
    return path


def test_analyze_reports_synthetic_session(tmp_path):
    csv_dir = tmp_path / 'csv'
    write_csv(csv_dir, 'degeneracy',
              ['stamp', 'valid', 'effective_points', 'residual_mean',
               'lambda0_n', 'lambda1_n', 'lambda2_n', 'lambda_ratio',
               'weak_dir_body_x', 'weak_dir_body_y', 'weak_dir_body_z',
               'ground_dominant', 'level', 'confidence'],
              [[1.0, 1, 120, 0.10, 0.02, 0.03, 0.04, 0.5, 1, 0, 0, 0, 0, 0.9],
               [2.0, 1, 100, 0.20, 0.02, 0.03, 0.04, 0.6, 1, 0, 0, 1, 0, 0.8],
               [3.0, 1, 80, 0.30, 0.02, 0.03, 0.04, 0.7, 1, 0, 0, 0, 2, 0.7],
               [4.0, 0, 0, 0.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0.0]])
    write_csv(csv_dir, 'time_sync',
              ['stamp', 'sport_header_stamp', 'sport_received_stamp',
               'header_minus_received', 'query_time', 'query_diff', 'timeout',
               'ptp_offset'],
              [[1.0, 100.001, 100.0, 0.001, 1.0, 0.0005, 0, ''],
               [2.0, 101.003, 101.0, 0.003, 2.0, '', 0, ''],
               [3.0, '', '', '', '', '', 1, '']])
    write_csv(csv_dir, 'zupt',
              ['stamp', 'zupt_active', 'v_body_norm', 'yaw_speed', 'gyro_var'],
              [[1.0, 0, 0.4, 0.01, ''],
               [2.0, 1, 0.01, 0.0, '']])
    write_csv(csv_dir, 'gating',
              ['stamp', 'p_vel_x', 'p_vel_y', 'p_vel_z',
               'sport_vel_b_x', 'sport_vel_b_y', 'sport_vel_b_z',
               'lio_vel_b_x', 'lio_vel_b_y', 'lio_vel_b_z',
               'innov_norm', 'gate_result',
               'cov_used_xx', 'cov_used_yy', 'cov_used_zz', 'source',
               'w_lidar_0', 'w_lidar_1', 'w_lidar_2',
               'w_sport_0', 'w_sport_1', 'w_sport_2', 'c_pvel'],
              [[1.0, 0.01, 0, 0, 0.4, 0, 0, 0.38, 0, 0, 0.02, 2, 0.01, 0.02, 0.03, 'sport_vel',
                0.1, 0.5, 1.0, 0.9, 0.5, 0.0, 0.8],
               [2.0, 0.02, 0, 0, 0.0, 0, 0, 0.0, 0, 0, 0.0, 1, 0.01, 0.02, 0.03, 'zupt',
                0.2, 0.2, 1.0, 0.8, 0.8, 0.0, 0.9],
               [3.0, 0.02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0, 'skip_timeout',
                0, 0, 0, 0, 0, 0, 0]])
    write_csv(csv_dir, 'odom',
              ['stamp', 'pos_x', 'pos_y', 'pos_z', 'vel_x', 'vel_y', 'vel_z',
               'p_vel_xx', 'p_vel_yy', 'p_vel_zz'],
              [[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.01, 0.02, 0.03],
               [2.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.01, 0.02, 0.03],
               [3.0, 2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.01, 0.02, 0.03]])

    report_path = tmp_path / 'report.json'
    result = subprocess.run(
        [sys.executable, str(ANALYZE), str(csv_dir), '--json', str(report_path)],
        capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    assert '[degeneracy]' in result.stdout
    assert '[gating]' in result.stdout

    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert report['missing'] == []
    assert report['degeneracy']['rows'] == 4
    assert report['degeneracy']['valid_rows'] == 3
    assert report['degeneracy']['levels'] == {'0': 3, '2': 1}
    assert report['time_sync']['timeout_rows'] == 1
    assert report['zupt']['zupt_active_rows'] == 1
    assert report['gating']['source_counts'] == {
        'sport_vel': 1, 'skip_timeout': 1, 'zupt': 1}
    assert report['gating']['c_pvel']['count'] == 3
    assert report['gating']['w_lidar_0']['p50'] == pytest.approx(0.1, abs=1e-6)
    assert report['odom']['path_length_m'] == pytest.approx(2.0, abs=1e-6)
    assert report['odom']['displacement_m'] == pytest.approx(2.0, abs=1e-6)
    assert report['odom']['straightness'] == pytest.approx(1.0, abs=1e-6)


def test_analyze_concatenates_rotated_chunks(tmp_path):
    csv_dir = tmp_path / 'csv'
    header = ['stamp', 'pos_x', 'pos_y', 'pos_z', 'vel_x', 'vel_y', 'vel_z',
              'p_vel_xx', 'p_vel_yy', 'p_vel_zz']
    write_csv(csv_dir, 'odom', header, [[1.0, 0, 0, 0, 1, 0, 0, 0, 0, 0]])
    (csv_dir / 'odom.0001.csv').write_text(
        ','.join(header) + '\n2.0,1,0,0,1,0,0,0,0,0\n', encoding='utf-8')

    result = subprocess.run(
        [sys.executable, str(ANALYZE), str(csv_dir)],
        capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    assert 'rows=2' in result.stdout


def test_analyze_missing_directory_is_an_error(tmp_path):
    result = subprocess.run(
        [sys.executable, str(ANALYZE), str(tmp_path / 'nope')],
        capture_output=True, text=True, check=False)
    assert result.returncode == 2
    assert 'not a directory' in result.stderr


def test_script_help_and_status():
    result = subprocess.run(
        ['bash', str(SCRIPT), 'help'], capture_output=True, text=True, check=False)
    assert result.returncode == 0
    assert 'Usage:' in result.stdout
    assert 'debug_record.sh view' in result.stdout
    assert '--rviz' in result.stdout
    assert '--with-driver' in result.stdout
    assert '--with-foxglove' in result.stdout
    assert '--nx-env' in result.stdout
    assert '--all' in result.stdout

    with pytest.MonkeyPatch.context() as monkeypatch:
        data_root = ROOT / '.debug_data_test_status'
        monkeypatch.setenv('ROS_HOME', str(ROOT / '.ros_home'))
        result = subprocess.run(
            ['bash', str(SCRIPT), 'status', '--data-root', str(data_root)],
            capture_output=True, text=True, check=False)
    assert result.returncode == 0
    assert '没有进行中的记录会话' in result.stdout


def test_script_config_is_valid():
    import yaml

    config = yaml.safe_load((ROOT / 'scripts' / 'debug_record.yaml').read_text(
        encoding='utf-8'))
    for key in ('data_root', 'min_free_gb', 'csv_max_mb', 'namespace',
                'ptp_interface', 'ethtool_reference', 'bag_topics',
                'required_topics', 'with_driver', 'with_foxglove',
                'foxglove_port', 'start_ptp', 'use_nx_env'):
        assert key in config, key
    assert '/{ns}/lio_degeneracy' in config['bag_topics']
    assert '{ns}' in config['required_topics'][0]


def test_fast_lio_debug_message_contract_exists():
    message = ROOT / 'src/external_pkg/slam/LIO/FAST_LIO/msg/LioDebugInfo.msg'
    text = message.read_text(encoding='utf-8')
    for field in ('std_msgs/Header header', 'float64 sport_header_stamp',
                  'float32[3] p_vel', 'uint8 gate_result', 'uint8 skip_reason',
                  'float32[9] cov_used', 'bool zupt_active',
                  'float32[3] w_lidar', 'float32[3] w_sport',
                  'float32 c_pvel'):
        assert field in text, field


def test_rviz_pose_config_is_valid():
    import yaml

    path = ROOT / 'src/slam/slam_debug_recorder/rviz/pose_debug.rviz'
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    manager = data['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'odom'

    displays = {display.get('Name'): display for display in manager['Displays']}
    assert 'TF (odom -> base_link)' in displays
    assert displays['Odometry (pose)']['Topic']['Value'] == 'Odometry'
    assert displays['Trajectory (path)']['Topic']['Value'] == 'path'
    assert displays['CloudRegistered']['Topic']['Value'] == 'cloud_registered'
    assert all(not display['Topic']['Value'].startswith('/')
               for name, display in displays.items() if 'Topic' in display)


def test_view_without_session_is_rejected(tmp_path):
    result = subprocess.run(
        ['bash', str(SCRIPT), 'view', '--data-root', str(tmp_path / 'no_session')],
        capture_output=True, text=True, check=False)
    assert result.returncode != 0
    assert '没有进行中的记录会话' in result.stdout + result.stderr
