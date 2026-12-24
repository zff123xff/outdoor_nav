"""Mode contracts and launch admission; no hardware nodes are executed."""
import importlib.util
from pathlib import Path
from unittest.mock import patch

import pytest

from robot_launch.bringup.real_modes import MODES, describe, require_ready, resolve_options

ROOT = Path(__file__).resolve().parents[1]


def test_gps_defaults_to_external_mavros_and_aligns_origin():
    defaults = resolve_options('gps_navigation', {})
    assert defaults['use_gps_lio_cloud'] == 'true'  # hardware is external
    external = resolve_options('gps_navigation', {'use_mid360': 'false'})
    assert external['use_gps_lio_cloud'] == 'true'
    assert resolve_options('gps_navigation', {'use_mid360': 'false', 'use_gps_lio_cloud': 'false'})['use_gps_lio_cloud'] == 'false'
    assert resolve_options('gps_navigation', {'use_mid360': 'false', 'use_sim_time': 'true'})['use_gps_lio_cloud'] == 'false'
    assert 'use_mavros' not in defaults
    assert defaults['use_auto_origin'] == 'true'
    assert defaults['robot_namespace'] == 'robot_1'
    require_ready('gps_navigation')
    text = describe('gps_navigation', {})
    assert 'mavros + mavros_global_rate' not in text
    assert 'mavros_odom_relay' not in text
    assert '[selected] [existing] gps_origin_alignment' in text
    assert 'auto_set_gp_origin' not in text
    simulation = resolve_options('gps_navigation', {'use_sim_time': 'true', 'use_auto_origin': 'false'})
    assert simulation['use_gps_lio_cloud'] == simulation['use_auto_origin'] == 'false'
    for key in ('use_go2w_driver', 'use_mid360', 'use_mavros', 'use_foxglove'):
        with pytest.raises(ValueError):
            resolve_options('gps_navigation', {key: 'true'})
        assert key not in resolve_options('gps_navigation', {key: 'false'})


@pytest.mark.parametrize('mode', ['lidar_mapping', 'network_nav'])
def test_lio_modes_do_not_select_legacy_localization_or_planner(mode):
    values = resolve_options(mode, {})
    assert 'use_mavros' not in values
    assert values['use_auto_origin'] == values['use_gps_lio_cloud'] == 'false'
    names = {c.name for c in MODES[mode].components}
    assert not names & {'straight_planner', 'nav2_input_bridge', 'mavros_odom_relay', 'auto_set_gp_origin'}
    assert MODES[mode].lifecycle_nodes.count('controller_server') == 1
    require_ready(mode)


@pytest.mark.parametrize('mode,options', [
    ('typo', {}), ('gps_navigation', {'robot_namespace': ''}),
    ('gps_navigation', {'robot_namespace': 'robot name'}),
    ('gps_navigation', {'use_mid360': 'typo'}),
    ('lidar_mapping', {'use_mavros': 'true'}),
    ('network_nav', {'use_auto_origin': 'true'}),
    ('network_nav', {'localization_source': 'mavros'}),
    ('lidar_mapping', {'inspection_search_mode': 'true'}),
    ('lidar_mapping', {'use_gps_lio_cloud': 'true'}),
    ('network_nav', {'use_gps_lio_cloud': 'true'}),
    ('gps_navigation', {'use_gps_lio_cloud': 'true', 'use_sim_time': 'true'}),
    ('gps_navigation', {'use_gps_lio_cloud': 'typo'}),
    ('gps_navigation', {'enable_lio_velocity_aiding': 'false'}),
])
def test_invalid_combinations_are_rejected(mode, options):
    with pytest.raises(ValueError):
        resolve_options(mode, options)


def load_entry():
    spec = importlib.util.spec_from_file_location('real_modes_entry', ROOT/'src/robot_launch/launch/real.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_for(mode, preview=False):
    from launch import LaunchContext
    context = LaunchContext()
    context.launch_configurations.update(
        nav_mode=mode, describe_mode=str(preview).lower(),
        **{key: 'auto' for key in load_entry().MODE_ARGUMENTS},
    )
    context.launch_configurations['robot_namespace'] = 'robot_2'
    return context


@pytest.mark.parametrize('mode', ['lidar_mapping', 'network_nav'])
def test_lio_modes_select_component_factory(mode):
    entry = load_entry()
    context = context_for(mode)
    with patch.object(entry.importlib, 'import_module') as factory:
        factory.return_value.generate_launch_description.return_value = object()
        actions = entry.bringup(context)
        factory.assert_called_once_with(MODES[mode].factory_module)
        assert len(actions) == 2


@pytest.mark.parametrize('mode', list(MODES))
def test_preview_never_imports_component_factory(mode):
    entry = load_entry()
    context = context_for(mode, preview=True)
    with patch.object(entry.importlib, 'import_module') as factory:
        actions = entry.bringup(context)
        factory.assert_not_called()
    assert len(actions) == 1
    from launch.actions import LogInfo
    assert isinstance(actions[0], LogInfo)
