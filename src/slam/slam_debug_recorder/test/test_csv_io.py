from types import SimpleNamespace

import pytest

from slam_debug_recorder.csv_io import RotatingCsvWriter, format_value
from slam_debug_recorder.fields import gating_source, norm3, stamp_seconds


def read_lines(path):
    with open(path, encoding='utf-8') as stream:
        return stream.read().splitlines()


def test_format_value_rules():
    assert format_value(None) == ''
    assert format_value(True) == '1'
    assert format_value(False) == '0'
    assert format_value(float('nan')) == ''
    assert format_value(float('inf')) == ''
    assert format_value(1760000000.123456) == '1760000000.123456'
    assert format_value(3) == '3'


def test_writes_header_and_rows(tmp_path):
    base = tmp_path / 'degeneracy.csv'
    writer = RotatingCsvWriter(base, ['stamp', 'valid', 'value'])
    writer.write([1.5, True, None])
    writer.write([2.5, False, 0.125])
    writer.close()
    lines = read_lines(base)
    assert lines[0] == 'stamp,valid,value'
    assert lines[1] == '1.5,1,'
    assert lines[2] == '2.5,0,0.125'


def test_header_is_written_even_without_rows(tmp_path):
    base = tmp_path / 'odom.csv'
    writer = RotatingCsvWriter(base, ['stamp', 'pos_x'])
    writer.close()
    assert read_lines(base) == ['stamp,pos_x']


def test_rotation_splits_files_and_keeps_headers(tmp_path):
    base = tmp_path / 'gating.csv'
    writer = RotatingCsvWriter(base, ['stamp', 'payload'], max_bytes=80)
    for index in range(50):
        writer.write([index, 'x' * 20])
    writer.close()
    files = sorted(tmp_path.glob('gating*.csv'))
    names = {path.name for path in files}
    assert 'gating.csv' in names
    assert 'gating.0001.csv' in names
    total = 0
    for path in files:
        lines = read_lines(path)
        assert lines[0] == 'stamp,payload'
        total += len(lines) - 1
    assert total == 50


def test_wrong_column_count_raises(tmp_path):
    writer = RotatingCsvWriter(tmp_path / 'x.csv', ['a', 'b'])
    with pytest.raises(ValueError):
        writer.write([1])
    writer.close()


def test_reopen_appends_without_duplicating_header(tmp_path):
    base = tmp_path / 'zupt.csv'
    first = RotatingCsvWriter(base, ['stamp', 'zupt_active'])
    first.write([1.0, True])
    first.close()
    second = RotatingCsvWriter(base, ['stamp', 'zupt_active'])
    second.write([2.0, False])
    second.close()
    assert read_lines(base) == ['stamp,zupt_active', '1.0,1', '2.0,0']


@pytest.mark.parametrize('gate,skip,expected', [
    (0, 0, 'none'),
    (1, 0, 'zupt'),
    (2, 0, 'sport_vel'),
    (3, 0, 'nonholo'),
    (4, 1, 'skip_timeout'),
    (4, 2, 'skip_innov'),
    (4, 3, 'skip_no_degen'),
    (4, 4, 'skip_invalid_state'),
    (4, 99, 'skip_unknown'),
    (99, 0, 'none'),
])
def test_gating_source_mapping(gate, skip, expected):
    assert gating_source(gate, skip) == expected


def test_stamp_seconds_variants():
    assert stamp_seconds(None) is None
    assert stamp_seconds(12.5) == 12.5
    assert stamp_seconds(SimpleNamespace(sec=10, nanosec=250000000)) == 10.25
    assert stamp_seconds(SimpleNamespace(sec=10, nsec=500000000)) == 10.5
    assert stamp_seconds(object()) is None
    assert stamp_seconds(float('nan')) is None


def test_norm3():
    assert norm3([3.0, 4.0, 0.0]) == 5.0
    assert norm3(None) is None
    assert norm3([1.0]) is None
    assert norm3([float('nan'), 0.0, 0.0]) is None


def test_headers_are_unique_tables():
    from slam_debug_recorder.fields import CSV_HEADERS
    assert set(CSV_HEADERS) == {'degeneracy', 'time_sync', 'zupt', 'gating', 'odom'}
    for name, header in CSV_HEADERS.items():
        assert len(header) == len(set(header)), name
