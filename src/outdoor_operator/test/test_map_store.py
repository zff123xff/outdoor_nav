import base64
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_store import read_grid, save_grid, within, resolve_map_root
from contracts import validate_road_graph


class MapTest(unittest.TestCase):
    def create_bundle(self, root, name='a'):
        source = Path(root) / name
        source.mkdir(parents=True)
        (source / 'map.yaml').write_text('image: map.pgm\nresolution: 0.2\norigin: [1, 2, 0]\n')
        (source / 'map.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([254, 205, 0, 254]))
        return source

    def test_project_root_without_map_subdirectory(self):
        with tempfile.TemporaryDirectory() as root:
            project = Path(root) / 'project'
            project.mkdir()
            self.assertFalse((project / 'map').exists())
            self.assertEqual(resolve_map_root(project), project)
            source = self.create_bundle(project, 'data/survey/a')
            self.assertEqual(within(resolve_map_root(project), 'data/survey/a'), source)
            self.assertEqual(read_grid(resolve_map_root(project), 'data/survey/a')['width'], 2)
            self.assertEqual(resolve_map_root(project, 'data'), project / 'data')
            with self.assertRaises(ValueError):
                resolve_map_root(project, root)

    def test_version_and_mask(self):
        with tempfile.TemporaryDirectory() as root:
            source = self.create_bundle(root)
            grid = read_grid(root, 'a')
            self.assertEqual(list(base64.b64decode(grid['cells'])), [0, 255, 100, 0])
            mask = base64.b64encode(bytes([1, 0, 0, 0])).decode()
            result = save_grid(root, 'a', grid['revision'], grid['cells'], mask, 'b')
            self.assertEqual(result['keepout_cells'], 1)
            saved=read_grid(root,'b')
            self.assertEqual(list(base64.b64decode(saved['cells'])), [100, 255, 100, 0])
            self.assertEqual(saved['mask'],mask)
            self.assertEqual(read_grid(root, 'a')['revision'], grid['revision'])
            existing=Path(root)/'b'/'sentinel.txt'
            existing.write_text('must survive')
            with self.assertRaises(ValueError):
                save_grid(root, 'a', grid['revision'], grid['cells'], mask, 'b')
            self.assertEqual(existing.read_text(),'must survive')
            with self.assertRaises(ValueError):
                within(root, '../outside')
            (Path(root)/'link').symlink_to(source,target_is_directory=True)
            with self.assertRaises(ValueError):
                within(root,'link')

    def test_nested_transformed_map_does_not_copy_pcd(self):
        with tempfile.TemporaryDirectory() as root:
            source=self.create_bundle(root,'floor/a')
            (source/'map.pcd').write_bytes(b'fixture')
            grid=read_grid(root,'floor/a')
            result=save_grid(root,'floor/a',grid['revision'],grid['cells'],grid['mask'],
                             'b',origin=[2,3,.5])
            self.assertEqual(result['directory'],'floor/b')
            self.assertFalse(result['pcd_copied'])
            self.assertFalse((Path(root)/'floor/b/optimized_map.pcd').exists())
            self.assertEqual(read_grid(root,'floor/b')['origin'],[2,3,.5])

    def test_source_mask_and_graph_revision(self):
        with tempfile.TemporaryDirectory() as root:
            source=self.create_bundle(root)
            grid=read_grid(root,'a')
            (source/'keepout.pgm').write_bytes(b'P5\n2 2\n255\n'+bytes([0,255,255,255]))
            with self.assertRaises(ValueError):
                save_grid(root,'a',grid['revision'],grid['cells'],grid['mask'],'b')
            self.assertFalse((Path(root)/'b').exists())
            grid=read_grid(root,'a')
            (source/'road_network.json').write_text('{"version":1,"frame_id":"robot_1/map","nodes":[],"edges":[]}')
            with self.assertRaises(ValueError):
                save_grid(root,'a',grid['revision'],grid['cells'],grid['mask'],'b')

    def test_graph_endpoints(self):
        graph={'version':1,'frame_id':'robot_1/map','nodes':[{'id':'a','x':0,'y':0},{'id':'b','x':1,'y':1}],
               'edges':[{'id':'e','from':'a','to':'b','width_m':1.0}]}
        self.assertEqual(len(validate_road_graph(graph)['edges']),1)
        graph['edges'][0]['to']='missing'
        with self.assertRaises(ValueError):
            validate_road_graph(graph)


if __name__ == '__main__':
    unittest.main()
