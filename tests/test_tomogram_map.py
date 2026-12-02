"""PCT tomogram geometry and multi-layer routing without a live robot."""
import pickle

import numpy as np
import pytest

from robot_launch.tomogram_map import TomogramMap


def write_map(path, connect_layers=True):
    data = np.full((5, 2, 5, 5), np.nan, dtype=np.float16)
    data[0] = 50.0
    data[0, 0] = 1.0
    data[0, 1] = 1.0
    data[3, 0] = 0.0
    data[3, 1] = 0.15 if connect_layers else 3.0
    data[4, 0] = 2.0
    data[4, 1] = 2.15 if connect_layers else 5.0
    with path.open('wb') as stream:
        pickle.dump({'data': data, 'resolution': 0.1, 'center': [0.0, 0.0],
                     'slice_h0': 0.0, 'slice_dh': 0.5}, stream)


def test_layered_route_keeps_height(tmp_path):
    path = tmp_path / 'stairs.pickle'
    write_map(path)
    tomogram = TomogramMap(path)
    route = tomogram.plan((-0.2, -0.2, 0.5), (0.2, 0.2, 0.65))
    assert route[0][2] == pytest.approx(0.5)
    assert route[-1][2] == pytest.approx(0.65, abs=0.01)
    assert len(route) > 2


def test_separate_floors_are_not_connected_by_xy_overlap(tmp_path):
    path = tmp_path / 'floors.pickle'
    write_map(path, connect_layers=False)
    tomogram = TomogramMap(path)
    with pytest.raises(ValueError, match='no traversable route'):
        tomogram.plan((-0.2, -0.2, 0.5), (0.2, 0.2, 3.5))


def test_unknown_ceiling_means_open_sky(tmp_path):
    path = tmp_path / 'open_sky.pickle'
    write_map(path)
    with path.open('rb') as stream:
        payload = pickle.load(stream)
    payload['data'][4, 0] = np.nan
    with path.open('wb') as stream:
        pickle.dump(payload, stream)
    tomogram = TomogramMap(path)
    assert tomogram.valid[0, 0, 0]
