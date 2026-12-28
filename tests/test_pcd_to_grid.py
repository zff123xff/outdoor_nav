"""Exercise the installed PCD projection tool on a small synthetic room."""
from pathlib import Path
import subprocess

import pytest
import yaml
from ament_index_python.packages import get_package_prefix


def test_pcd_to_grid_marks_floor_obstacles_and_unknown(tmp_path):
    executable = Path(get_package_prefix('lio_backend')) / 'lib/lio_backend/pcd_to_grid'
    if not executable.is_file():
        pytest.skip('lio_backend pcd_to_grid has not been built')
    points = [(x / 5, y / 5, 0.0) for x in range(11) for y in range(11)]
    points.extend((1.0, 1.0, z / 10) for z in range(3, 16))
    pcd = tmp_path / 'room.pcd'
    pcd.write_text('''# .PCD v0.7
VERSION 0.7
FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
WIDTH {n}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {n}
DATA ascii
'''.format(n=len(points)) + ''.join(f'{x} {y} {z}\n' for x, y, z in points))
    output = tmp_path / 'grid'
    result = subprocess.run([str(executable), str(pcd), str(output), '0.2'],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    metadata = yaml.safe_load((output / 'map.yaml').read_text())
    assert metadata['resolution'] == 0.2
    pgm = (output / 'map.pgm').read_bytes()
    header = pgm.split(b'\n', 3)
    assert header[0] == b'P5'
    width, height = map(int, header[1].split())
    pixels = header[3]
    assert len(pixels) == width * height
    assert {0, 205, 254} <= set(pixels)


def _write_pcd(path, points):
    path.write_text(
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
        "TYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA ascii\n" +
        "".join(f"{x} {y} {z}\n" for x, y, z in points))


def _generate(tmp_path, points):
    executable = Path(get_package_prefix('lio_backend')) / 'lib/lio_backend/pcd_to_grid'
    if not executable.is_file():
        pytest.skip('lio_backend pcd_to_grid has not been built')
    pcd = tmp_path / 'surface.pcd'
    _write_pcd(pcd, points)
    output = tmp_path / 'grid'
    result = subprocess.run([str(executable), str(pcd), str(output), '0.1'],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    meta = yaml.safe_load((output / 'map.yaml').read_text())
    _, size, _, pixels = (output / 'map.pgm').read_bytes().split(b'\n', 3)
    width, height = map(int, size.split())
    def at(x, y):
        import math
        i = math.floor((x-meta['origin'][0])/meta['resolution'])
        j = math.floor((y-meta['origin'][1])/meta['resolution'])
        return pixels[(height-1-j)*width+i]
    return at, pixels


def test_flat_floor_min_obstacle_height_and_unknown(tmp_path):
    points = [(x/10+.05, y/10+.05, 0.) for x in range(40) for y in range(30)
              if (x, y) != (22, 12)]
    points.extend([(1.05, 1.05, .29), (1.25, 1.05, .31)])
    at, _ = _generate(tmp_path, points)
    assert at(1.05, 1.05) == 254
    assert at(1.25, 1.05) == 0
    assert at(2.25, 1.25) == 205  # Missing return remains unknown.


def test_sloped_floor_does_not_become_wall(tmp_path):
    points = [(x/10+.05, y/10+.05, .12*(x/10+.05))
              for x in range(80) for y in range(20)]
    points.append((6.25, 1.05, .12*6.25+.45))
    at, pixels = _generate(tmp_path, points)
    assert at(6.15, 1.05) == 254
    assert at(6.25, 1.05) == 0
    assert pixels.count(0) == 1


def test_unobserved_support_does_not_clear_isolated_platform(tmp_path):
    points = [(x/10+.05, y/10+.05, 0.) for x in range(40) for y in range(30)]
    points.extend((8+x/10+.05, 1+y/10+.05, .8)
                  for x in range(10) for y in range(10))
    at, _ = _generate(tmp_path, points)
    assert at(8.45, 1.45) == 0  # No plausible local floor support.



def test_sparse_tile_interpolates_height_but_not_unobserved_cells(tmp_path):
    points = [(x/10+.05, y/10+.05, 0.) for x in range(30) for y in range(20)
              if not (10 <= x < 20 and y < 10)]
    points.append((1.55, .55, 0.))
    at, _ = _generate(tmp_path, points)
    assert at(1.55, .55) == 254
    assert at(1.65, .55) == 205
