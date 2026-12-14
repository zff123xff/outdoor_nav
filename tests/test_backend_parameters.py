"""Startup checks against the built ROS 2 backend executable."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


class Parameters(unittest.TestCase):
    def start(self, yaml, valid=True):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'params.yaml'
            path.write_text('/**:\n  ros__parameters:\n' +
                            ''.join(f'    {key}: {value}\n' for key, value in yaml.items()))
            with subprocess.Popen([os.environ['LIO_BACKEND_BINARY'], '--ros-args',
                                   '-r', '__ns:=/backend_parameter_test',
                                   '--params-file', str(path)], stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True) as proc:
                try:
                    out = proc.communicate(timeout=1.5)[0]
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    out = proc.communicate(timeout=5)[0]
                    self.assertTrue(valid, out)
                    return out
                self.assertFalse(valid, out)
                self.assertEqual(proc.returncode, 1, out)
                return out

    def test_legacy(self):
        out = self.start(dict(voxel_size=0.17))
        self.assertEqual(out.count('=0.17(voxel_size)'), 9)
        self.assertIn('ndt_overlap_distance=0.34(2*voxel_size)', out)

    def test_override(self):
        out = self.start(dict(voxel_size=0.17, keyframe_voxel_size=0.05,
                              ndt_overlap_distance=0.6))
        self.assertEqual(out.count('=0.17(voxel_size)'), 8)
        self.assertIn('keyframe_voxel_size=0.05(explicit)', out)
        self.assertIn('ndt_overlap_distance=0.6(explicit)', out)

    def test_invalid(self):
        for key, value in [('voxel_size', 0.0), ('ray_step_ratio', -1.0),
                           ('evidence_voxel_size', '.nan'), ('output_map_voxel_size', '.inf'),
                           ('ray_max_length', 0.4), ('ndt_overlap_distance', 0.0),
                           ('performance_statistics_period_s', 0.01)]:
            with self.subTest(key=key):
                self.assertIn(key, self.start({key: value}, False))


if __name__ == '__main__':
    unittest.main()
