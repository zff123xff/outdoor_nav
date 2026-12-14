"""Exercise a fourth scan while a three-frame service snapshot is rebuilding."""
import os
from pathlib import Path
import re
import tempfile

import rclpy
from tf2_ros import StaticTransformBroadcaster
from check_new_map_origin import run_case


def main():
    rclpy.init()
    probe = rclpy.create_node('save_statistics_probe')
    try:
        with tempfile.TemporaryDirectory() as tmp:
            # Keep UDP messages below one DDS fragment, stress the save pass with short steps.
            surface = [(20.04 + .125 * i, -2.96 + .125 * j, -.25, 5.)
                       for i in range(48) for j in range(48)]
            run_case(probe, StaticTransformBroadcaster(probe), os.environ['LIO_BACKEND_BINARY'],
                     tmp, 'save_stats', (.19, -.24, 1.13), (-3.2, 4.4, 1.6),
                     ['-p', 'diagnostics_enabled:=true', '-p', 'voxel_size:=0.1',
                      '-p', 'ray_step_ratio:=0.05', '-p', 'performance_statistics_enabled:=true',
                      '-p', 'performance_statistics_period_s:=0.5'], surface, concurrent=True)
            log = (Path(tmp) / 'save_stats/backend.log').read_text()
            print('\n'.join(line for line in log.splitlines() if 'perf ' in line))
            for stage in ('online.frame', 'online.keyframe', 'online.input_filter', 'save.loop',
                          'save.ceres', 'save.evidence', 'save.geometry', 'save.ray_traversal',
                          'save.pcd', 'save.total'):
                assert f'perf {stage} n=' in log, stage
            expected = next(Path(tmp).glob('save_stats/map_*/optimized_map.pcd')).stat().st_size
            assert re.search(r'perf save\.pcd .* out=' + str(expected) + ' ', log)
            assert re.search(r'perf save\.ray_traversal .* work=[1-9]', log)
            print('PASS: fourth keyframe processed during three-keyframe snapshot, aggregated statistics')
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
