"""Compare ROS service artifacts with an optional pre-refactor executable."""
import csv
import os
from pathlib import Path
import struct
import tempfile

import rclpy
from tf2_ros import StaticTransformBroadcaster
from check_new_map_origin import run_case


def main():
    rclpy.init()
    probe = rclpy.create_node('resolution_probe')
    tf = StaticTransformBroadcaster(probe)
    binary = os.environ['LIO_BACKEND_BINARY']
    config = Path(__file__).resolve().parents[1] / 'src/external_pkg/slam/LIO/lio_backend/config/backend.yaml'
    surface = [(3.04 + i * .15, -1.46 + j * .15, -.25, float(i + j * 20))
               for i in range(20) for j in range(20)]

    def sample(exe, args):
        with tempfile.TemporaryDirectory() as tmp:
            run_case(probe, tf, exe, tmp, 'resolution_case', (.19, -.24, 1.13),
                     (-3.2, 4.4, 1.6), ['-p', 'diagnostics_enabled:=true', *args],
                     surface, [(1.04, 1.04, -.25, 999.)])
            directory, = Path(tmp).glob('*/map_*')
            with (directory / 'static_voxel_evidence.csv').open() as stream:
                rows = sorted(csv.DictReader(stream), key=lambda row: tuple(row.values()))
            data = (directory / 'optimized_map.pcd').read_bytes().split(b'DATA binary\n')[1]
            points = sorted(struct.iter_unpack('<ffff', data))
            meta = dict(line.split(' ', 1) for line in (directory / 'metadata.txt').read_text().splitlines())
            meta.pop('map_id')
            assert any(row['retained'] == '0' for row in rows)
            assert all(p[3] < 999 for p in points)
            assert all(set(row['hit_keyframe_ids'].split(';')).isdisjoint(
                set(row['free_keyframe_ids'].split(';')) - {''}) for row in rows)
            print(exe, args, len(rows), 'cells', len(points), 'points', flush=True)
            return rows, points, meta

    try:
        old = sample(os.environ.get('LIO_BASELINE_BINARY', binary), ['-p', 'voxel_size:=0.1'])
        defaults = ['--params-file', str(config)]
        new = sample(binary, defaults)
        assert old[:2] == new[:2]
        assert old[2].items() <= new[2].items()
        changed = defaults + ['-p', 'registration_source_voxel_size:=0.8']
        assert sample(binary, changed) == new
        sparse, _, _ = sample(binary, defaults + ['-p', 'raycast_source_voxel_size:=0.3'])
        for dense, thin in zip(new[0], sparse, strict=True):
            for field in ('voxel_x', 'voxel_y', 'voxel_z', 'hit_keyframe_ids'):
                assert dense[field] == thin[field]
            assert set(thin['free_keyframe_ids'].split(';')) - {''} <= set(dense['free_keyframe_ids'].split(';'))
        coarse = changed + ['-p', 'evidence_voxel_size:=0.3', '-p', 'raycast_source_voxel_size:=0.3']
        rows, points, _ = sample(binary, coarse)
        assert len(points) > len(rows)
        other, fewer, _ = sample(binary, coarse + ['-p', 'output_map_voxel_size:=0.3'])
        assert other == rows and len(fewer) < len(points)
        assert sample(binary, ['--params-file', str(config.with_name('backend_nx_test.yaml'))])[:2] == (rows, points)
        assert sample(binary, defaults + ['-p', 'pcd_only:=true'])[:2] == new[:2]
        loop = ['-p', 'loop_min_separation:=2']
        reference = sample(os.environ.get('LIO_BASELINE_BINARY', binary),
                           ['-p', 'voxel_size:=0.1', *loop])
        rebuilt = sample(binary, defaults + loop)
        assert reference[:2] == rebuilt[:2]
        assert reference[2].items() <= rebuilt[2].items()
        print('Loop edges accepted:', rebuilt[2]['loop_edges'])
        print('PASS: evidence, XYZI, metadata, source independence, independent output grid')
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
