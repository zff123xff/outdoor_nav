from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def test_ground_tilt_correction_frame_is_removed():
    assert not (ROOT / 'src/robot_launch/robot_launch/ground_tilt_filter.py').exists()
    for relative in (
        'src/robot_launch/robot_launch/bringup/nav2.py',
        'src/robot_launch/config/go2w_nav2.yaml',
    ):
        source = (ROOT / relative).read_text(encoding='utf-8')
        assert 'ground_height_reference' not in source


def test_costmaps_use_global_map_and_local_odom():
    config = yaml.safe_load(
        (ROOT / 'src/robot_launch/config/go2w_nav2.yaml').read_text(encoding='utf-8'))
    global_costmap = config['global_costmap']['global_costmap']['ros__parameters']
    local_costmap = config['local_costmap']['local_costmap']['ros__parameters']
    assert global_costmap['global_frame'] == 'map'
    assert local_costmap['global_frame'] == 'odom'
    assert global_costmap['robot_base_frame'] == 'base_link'
    assert local_costmap['robot_base_frame'] == 'base_link'


def test_only_bridge_and_global_adapter_own_dynamic_tf_edges():
    fast_lio = (ROOT / 'src/slam/FAST_LIO/src/laserMapping.cpp').read_text(
        encoding='utf-8')
    assert 'TransformBroadcaster' not in fast_lio
    assert 'camera_init' not in fast_lio
    assert 'common.odom_frame' in fast_lio
    assert 'common.body_frame' in fast_lio

    bridge = (ROOT / 'src/navigation2/nav2_input_bridge/src/input_bridge_node.cpp').read_text(
        encoding='utf-8')
    assert 'lookupTransform(' in bridge
    assert 'odom_source * base_from_imu.inverse()' in bridge

    backend = (ROOT / 'src/slam/lio_backend/src/backend_node.cpp').read_text(
        encoding='utf-8')
    assert 'TransformBroadcaster' not in backend
    assert '*map_match * raw.inverse()' in backend
    assert 'lookupTransform(' in backend
    assert 'publish_map_to_odom(*map_to_odom_, odom.header.stamp)' in backend


def test_gps_mode_selects_mavros_odom_and_optional_lio_is_isolated():
    point_goal = (ROOT / 'src/robot_launch/robot_launch/bringup/point_goal.py').read_text(
        encoding='utf-8')
    mavros = (ROOT / 'src/robot_launch/robot_launch/bringup/mavros.py').read_text(
        encoding='utf-8')
    bridge = (ROOT / 'src/navigation2/nav2_input_bridge/src/input_bridge_node.cpp').read_text(
        encoding='utf-8')
    assert '"input_odom_topic": "mavros/odom"' in point_goal
    assert '"input_odom_fallback_topic": ""' in point_goal
    assert '"use_static_map_odom": LaunchConfiguration("gps_road_static_identity", default="true")' in point_goal
    assert "SetLaunchConfiguration('gps_road_static_identity', 'false')" in point_goal
    assert 'fastlio_mapping' not in point_goal
    aiding = (ROOT / 'src/robot_launch/robot_launch/bringup/gps_lio_aiding.py').read_text()
    assert "('Odometry', 'gps_lio/odometry')" in aiding
    assert "'publish.imu_propagation_seed': True" in aiding
    assert "'common.odom_frame': ns + '/gps_lio_internal'" in aiding
    assert "'publish.scan_publish_en': False" in aiding
    assert "'publish.body_without_world': True" in aiding
    assert "name='fast_lio_gps'" in aiding
    assert 'gps_lio_aiding' not in point_goal
    hardware = (ROOT / 'src/robot_launch/launch/hardware.launch.py').read_text()
    assert 'OpaqueFunction(function=gps_lio_aiding.compose)' in hardware
    assert "'enable_lio_velocity_aiding', default_value='true'" in hardware
    assert 'gps_lio/cloud_registered_body' in point_goal
    assert 'enable_lio_velocity_aiding' not in point_goal
    assert '"use_gps_lio_cloud": LaunchConfiguration("use_gps_lio_cloud")' in point_goal
    assert 'lio_backend' not in aiding
    assert '"tf.send": False' in mavros
    assert 'source_frame == tf_imu_frame_id_' in bridge
    assert 'odom_source * base_from_imu.inverse()' in bridge
    assert 'if (source_frame == tf_imu_frame_id_)' in bridge


def test_active_fastlio_launch_profiles_share_mount_configuration():
    paths = (
        'src/slam/lio_backend/launch/slam.launch.py',
        'src/slam/FAST_LIO/launch/mapping.launch.py',
        'src/robot_launch/robot_launch/bringup/network_nav.py',
    )
    for relative in paths:
        source = (ROOT / relative).read_text(encoding='utf-8')
        assert 'read_mounts' in source, relative
        assert 'fastlio_extrinsic_T' in source and 'fastlio_extrinsic_R' in source, relative
        assert 'extrinsic_est_en' in source and 'False' in source, relative

    profile_dir = ROOT / 'src/slam/FAST_LIO/config'
    for profile in ('mid360.yaml', 'avia.yaml', 'horizon.yaml',
                    'ouster64.yaml', 'velodyne.yaml'):
        data = yaml.safe_load((profile_dir / profile).read_text(encoding='utf-8'))
        mapping = data['/**']['ros__parameters']['mapping']
        assert not {'extrinsic_est_en', 'extrinsic_T', 'extrinsic_R'} & mapping.keys(), profile
