import base64
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_store import read_grid, save_grid, within


class MapTest(unittest.TestCase):
    def test_version_and_mask(self):
        with tempfile.TemporaryDirectory() as root:
            source = Path(root) / 'a'
            source.mkdir()
            (source / 'map.yaml').write_text('image: map.pgm\nresolution: 0.2\norigin: [1, 2, 0]\n')
            (source / 'map.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([254, 205, 0, 254]))
            grid = read_grid(root, 'a')
            self.assertEqual(list(base64.b64decode(grid['cells'])), [0, 255, 100, 0])
            mask = base64.b64encode(bytes([1, 0, 0, 0])).decode()
            result = save_grid(root, 'a', grid['revision'], grid['cells'], mask, 'b')
            self.assertEqual(result['keepout_cells'], 1)
            self.assertEqual(list(base64.b64decode(read_grid(root, 'b')['cells'])), [100, 255, 100, 0])
            self.assertEqual(read_grid(root, 'a')['revision'], grid['revision'])
            with self.assertRaises(ValueError):
                save_grid(root, 'a', grid['revision'], grid['cells'], mask, 'b')
            with self.assertRaises(ValueError):
                within(root, '../outside')


if __name__ == '__main__':
    unittest.main()
