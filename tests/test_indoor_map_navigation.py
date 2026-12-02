"""Validate the map navigation launch without starting ROS processes."""
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_launch.bringup.network_nav import _compose
from robot_launch.bringup import network_nav
from robot_launch.bringup import nav2


ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / 'src/robot_launch/config/go2w_nav2.yaml'


def context_for(directory, source='auto'):
    context = LaunchContext()
    context.launch_configurations.update({
        'robot_namespace': 'robot_2', 'map_directory': str(directory),
        'map_source': source, 'map_path': '', 'params_file': str(PARAMS),
        'pcd_grid_resolution': '0.2',
        'tomogram_path': '',
        'use_sim_time': 'false', 'use_mid360': 'false',
        'use_foxglove': 'false', 'use_go2w_driver': 'false',
    })
    return context


def test_pcd_navigation_generates_planning_grid_without_topology(tmp_path, monkeypatch):
    (tmp_path / 'optimized_map.pcd').write_bytes(b'pcd')
    output = tmp_path / 'generated'
    output.mkdir()
    (output / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    (output / 'map.yaml').write_text('image: map.pgm\nresolution: 0.2\n')
    calls = []
    def generate(pcd, resolution):
        calls.append((pcd, resolution))
        return str(output / 'map.yaml')
    monkeypatch.setattr(network_nav, '_generate_grid_from_pcd', generate)
    nodes = [action for action in _compose(context_for(tmp_path)) if isinstance(action, Node)]
    assert calls == [(str(tmp_path / 'optimized_map.pcd'), '0.2')]
    packages = {action.node_package for action in nodes}
    assert {'nav2_map_server', 'nav2_planner', 'nav2_net_system'} <= packages
    assert 'nav2_net_planner' not in packages
    context = context_for(tmp_path)
    path = nav2._rewrite_params_with_namespace(
        context, LaunchConfiguration('params_file'), LaunchConfiguration('robot_namespace'))
    rewritten = yaml.safe_load(Path(path).read_text())
    assert rewritten['/robot_2/planner_server']['ros__parameters']['GridBased']['plugin'] == \
        'nav2_navfn_planner/NavfnPlanner'
    costmap = rewritten['/robot_2/global_costmap/global_costmap']['ros__parameters']
    assert costmap['global_frame'] == 'robot_2/map'
    assert costmap['static_layer']['map_topic'] == '/robot_2/map'


def test_selected_pcd_reuses_map_yaml_in_its_directory(tmp_path, monkeypatch):
    pcd = tmp_path / 'custom.pcd'
    pcd.write_bytes(b'pcd')
    (tmp_path / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    grid = tmp_path / 'map.yaml'
    grid.write_text('image: map.pgm\nresolution: 0.1\n')
    monkeypatch.setattr(network_nav, '_generate_grid_from_pcd',
                        lambda *_: pytest.fail('existing map.yaml should be reused'))
    context = context_for(tmp_path, 'pcd')
    context.launch_configurations['map_path'] = str(pcd)
    nodes = [action for action in _compose(context) if isinstance(action, Node)]
    assert any(action.node_package == 'nav2_map_server' for action in nodes)
    assert any(action.node_package == 'nav2_planner' for action in nodes)


def test_grid_localization_needs_map_image_but_not_pcd_or_topology(tmp_path):
    (tmp_path / 'map.yaml').write_text('image: map.pgm\n')
    with pytest.raises(RuntimeError, match='image file is missing'):
        _compose(context_for(tmp_path, 'grid'))
    (tmp_path / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
    nodes = [action for action in _compose(context_for(tmp_path, 'grid')) if isinstance(action, Node)]
    assert any(action.node_package == 'nav2_amcl' for action in nodes)
    assert any(action.node_package == 'nav2_planner' for action in nodes)


def test_pcd_converter_failure_does_not_fall_back_to_topology(tmp_path, monkeypatch):
    (tmp_path / 'optimized_map.pcd').write_bytes(b'pcd')
    (tmp_path / 'net.yaml').write_text('nodes: []\n')
    def fail(*_):
        raise RuntimeError('no safe floor evidence')
    monkeypatch.setattr(network_nav, '_generate_grid_from_pcd', fail)
    with pytest.raises(RuntimeError, match='no safe floor evidence'):
        _compose(context_for(tmp_path, 'pcd'))


def test_tomogram_uses_layered_planner_without_flattening(tmp_path):
    (tmp_path / 'optimized_map.pcd').write_bytes(b'pcd')
    (tmp_path / 'stairs.pickle').write_bytes(b'placeholder')
    context = context_for(tmp_path, 'pcd')
    context.launch_configurations['tomogram_path'] = 'stairs.pickle'
    nodes = [action for action in _compose(context) if isinstance(action, Node)]
    packages = {action.node_package for action in nodes}
    assert 'robot_launch' in packages
    assert 'nav2_planner' not in packages
    assert 'nav2_map_server' not in packages
