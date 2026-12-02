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
