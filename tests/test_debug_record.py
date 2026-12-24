"""Preserved message and RViz contracts after retiring diagnostic scripts."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_fast_lio_debug_message_contract_exists():
    message = ROOT / 'src/slam/FAST_LIO/msg/LioDebugInfo.msg'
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
