"""Versioned global grid tests without ROS dependencies."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/robot_launch'))
from robot_launch.pcd_grid_cache import prepare_pcd_grid


class TestVersionedGrid(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.pcd = self.root / 'map.pcd'
        self.pcd.write_bytes(b'first version')
        self.calls = 0

    def generate(self, pcd, path, resolution):
        self.calls += 1
        (path / 'map.yaml').write_text('image: map.pgm\n')
        (path / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xfe')

    def test_reuses_only_matching_pcd_and_configuration(self):
        (self.root / 'map.yaml').write_text('legacy map, do not overwrite')
        a, temporary = prepare_pcd_grid(self.pcd, self.root, .1, self.generate)
        b, _ = prepare_pcd_grid(self.pcd, self.root, .1, self.generate)
        self.assertEqual(a, b)
        self.assertFalse(temporary)
        self.assertEqual(self.calls, 1)
        self.assertNotEqual(a, self.root / 'map.yaml')
        self.assertEqual((self.root / 'map.yaml').read_text(), 'legacy map, do not overwrite')
        self.pcd.write_bytes(b'updated version')
        c, _ = prepare_pcd_grid(self.pcd, self.root, .1, self.generate)
        self.assertNotEqual(a, c)
        self.assertEqual(self.calls, 2)
        d, _ = prepare_pcd_grid(self.pcd, self.root, .2, self.generate)
        self.assertNotEqual(c, d)
        self.assertEqual(self.calls, 3)

    def test_invalid_grid_or_concurrent_source_change_not_published(self):
        def incomplete(pcd, path, resolution):
            (path / 'map.yaml').write_text('image: map.pgm')
        with self.assertRaisesRegex(RuntimeError, 'incomplete'):
            prepare_pcd_grid(self.pcd, self.root, .1, incomplete)
        self.assertEqual(list((self.root / '.navigation_grid').iterdir()), [])
        def changing_source(pcd, path, resolution):
            self.generate(pcd, path, resolution)
            pcd.write_bytes(b'mutated while generating')
        with self.assertRaisesRegex(RuntimeError, 'PCD changed'):
            prepare_pcd_grid(self.pcd, self.root, .1, changing_source)
        self.assertEqual(list((self.root / '.navigation_grid').iterdir()), [])


if __name__ == '__main__':
    unittest.main()
