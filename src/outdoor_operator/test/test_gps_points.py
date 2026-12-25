import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src/external_pkg/multi_goal_to_gp_goal'))
from gps_points_store import (FILENAME, configured_origin, coordinates,
                              create_folder, create_json, list_json, decode_note, edit_points, load_points,
                              origin_from_parameters)


class GpsPointStoreTest(unittest.TestCase):
    def test_create_edit_delete_reload(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            d = create_folder(root, '校园常用点')
            other = create_folder(root, '另一个任务')
            self.assertEqual(load_points(d), [])
            points, first = edit_points(d, 'create', latitude=30.1234567, longitude=120.1234567,
                                        altitude=12.5, note='测试位置 A')
            points, second = edit_points(d, 'create', latitude=30.1235000, longitude=120.1235000,
                                         altitude=13.25, note='测试位置 B')
            self.assertNotEqual(first, second)
            self.assertEqual(load_points(d), points)
            self.assertEqual(load_points(other), [])
            self.assertIn('测试位置 A', (d/FILENAME).read_text())
            points, selected = edit_points(d, 'update', first, 30.1234568, 120.1234567, 10., '新备注')
            self.assertEqual(selected, first)
            self.assertEqual(points[0]['id'], first)
            self.assertEqual(points[1]['id'], second)
            self.assertEqual(load_points(d)[0]['note'], '新备注')
            edit_points(d, 'delete', first)
            self.assertEqual([p['id'] for p in load_points(d)], [second])
            with self.assertRaises(ValueError):
                edit_points(d, 'delete', first)
            self.assertEqual(len(load_points(d)), 1)

    def test_empty_folder_and_independent_named_jsons(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = create_folder(Path(tmp), '校园巡检')
            self.assertEqual(list(folder.iterdir()), [])
            create_json(folder, '东区.json')
            create_json(folder, '西区.json')
            self.assertEqual(set(list_json(folder)), {'东区.json', '西区.json'})
            points, point_id = edit_points(folder, 'create', latitude=30.8135576,
                                           longitude=120.8344712, altitude=9.7,
                                           note='东门旁边', filename='东区.json')
            self.assertEqual(load_points(folder, '东区.json'), points)
            self.assertEqual(load_points(folder, '西区.json'), [])
            self.assertFalse((folder/FILENAME).exists())
            with self.assertRaises(FileExistsError):
                create_json(folder, '东区.json')
            with self.assertRaises(ValueError):
                create_json(folder, '../outside.json')
            self.assertEqual(load_points(folder, '东区.json')[0]['id'], point_id)

    def test_unicode_note_wire_round_trip(self):
        text = '教学楼东侧停车点 ABC 123 🚗\n双引号 "测试" 反斜杠 \\'
        payload = json.dumps(text, ensure_ascii=True)
        self.assertEqual(len(payload), len(payload.encode('utf-8')))
        self.assertEqual(decode_note('', payload), text)
        self.assertEqual(decode_note('原始中文备注'), '原始中文备注')
        self.assertEqual(decode_note('old', '""'), '')
        with self.assertRaises(ValueError):
            decode_note('', '123')
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            points, point_id = edit_points(d, 'create', latitude=30., longitude=120.,
                                          altitude=10., note=decode_note('', payload))
            self.assertEqual(load_points(d)[0]['note'], text)
            self.assertIn('教学楼东侧停车点', (d/FILENAME).read_text(encoding='utf-8'))
            state = json.loads(json.dumps(dict(points=points), ensure_ascii=True))
            self.assertEqual(state['points'][0]['note'], text)
            edit_points(d, 'update', point_id, 30., 120., 10., decode_note('', '""'))
            self.assertEqual(load_points(d)[0]['note'], '')

    def test_input_and_file_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            self.assertEqual(load_points(d), [])
            for vals in [(91,0,0),(0,181,0),(0,0,math.nan),(True,0,0)]:
                with self.assertRaises(ValueError):
                    edit_points(d, 'create', latitude=vals[0], longitude=vals[1], altitude=vals[2])
            self.assertFalse((d/FILENAME).exists())
            (d/FILENAME).write_text('not json')
            with self.assertRaises(ValueError):
                edit_points(d, 'create', latitude=0., longitude=0., altitude=0.)
            self.assertEqual((d/FILENAME).read_text(), 'not json')
            with self.assertRaises(ValueError):
                create_folder(d, '../outside')
            self.assertEqual(coordinates(-90, 180, -12), (-90.,180.,-12.))

    def test_configured_and_runtime_reference(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'params.yaml'
            for header in ['nav2_input_bridge:', '/robot_1/nav2_input_bridge:']:
                path.write_text(header + '\n  ros__parameters:\n    reference_latitude: 30.8135729\n'
                                '    reference_longitude: 120.8344527\n    reference_altitude: 9.66759603577749\n')
                self.assertEqual(configured_origin(path,'robot_1'), (30.8135729, 120.8344527, 9.66759603577749))
            values = [SimpleNamespace(type=3,double_value=x) for x in (30.9,120.8,11.)]
            values.append(SimpleNamespace(type=4,string_value='robot_1/map'))
            self.assertEqual(origin_from_parameters(values,'robot_1/map'),(30.9,120.8,11.))
            with self.assertRaises(ValueError):
                origin_from_parameters(values,'robot_2/map')
            path.write_text('other_node: {ros__parameters: {reference_latitude: 0}}')
            with self.assertRaises(ValueError):
                configured_origin(path,'robot_1')


if __name__ == '__main__':
    unittest.main()
