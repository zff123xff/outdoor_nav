"""Project-local GPS point collections; coordinates remain geographic on disk."""
import json
import math
import os
from pathlib import Path
import tempfile
import uuid

import yaml

FILENAME = 'gps_points.json'
REFERENCE_NAMES = ('reference_latitude', 'reference_longitude', 'reference_altitude')


def coordinates(latitude, longitude, altitude):
    vals = (latitude, longitude, altitude)
    if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in vals):
        raise ValueError('经纬高必须是有限数值')
    if abs(latitude) > 90 or abs(longitude) > 180:
        raise ValueError('纬度应在 [-90,90]，经度应在 [-180,180]')
    return tuple(float(v) for v in vals)


def origin_from_parameters(vals, frame):
    """Same active reference contract as the navigation goal service."""
    if (len(vals) != 4 or any(v.type != 3 for v in vals[:3])
            or vals[3].type != 4 or vals[3].string_value != frame):
        raise ValueError('Active ENU reference/frame unavailable')
    return coordinates(*(v.double_value for v in vals[:3]))


def configured_origin(path, namespace):
    """Read the node selector used by robot_launch, before navigation starts."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    if not isinstance(data, dict):
        raise ValueError('GPS 参数文件不是有效的 ROS 参数 YAML')
    target = '/' + namespace.strip('/') + '/nav2_input_bridge'
    params = {}
    def walk(path, value):
        if not isinstance(value, dict):
            return
        if path == target and isinstance(value.get('ros__parameters'), dict):
            params.update(value['ros__parameters'])
        for key, child in value.items():
            if key != 'ros__parameters':
                walk(path + '/' + key, child)
    for key,value in data.items():
        walk(key if key.startswith('/') else '/' + namespace.strip('/') + '/' + key, value)
    return coordinates(*(params.get(k) for k in REFERENCE_NAMES))


def decode_note(note, note_json=''):
    """Decode the optional ASCII JSON wire value; leave direct ROS callers compatible."""
    if not note_json:
        return note
    value = json.loads(note_json)
    if not isinstance(value, str):
        raise ValueError('备注 JSON 必须是字符串')
    return value


def make_point(point_id, latitude, longitude, altitude, note):
    if not isinstance(point_id, str) or not point_id:
        raise ValueError('GPS 点 ID 无效')
    if not isinstance(note, str):
        raise ValueError('备注必须是字符串')
    lat, lon, alt = coordinates(latitude, longitude, altitude)
    return dict(id=point_id, latitude=lat, longitude=lon, altitude=alt, note=note)


def json_path(directory, filename):
    if (not filename or filename != filename.strip() or filename.startswith('.') or
            '/' in filename or '\\' in filename or not filename.lower().endswith('.json')):
        raise ValueError('请输入单个有效的 JSON 文件名')
    path = Path(directory) / filename
    if path.is_symlink():
        raise ValueError('GPS 点文件不能是符号链接')
    return path


def list_json(directory):
    return sorted(p.name for p in Path(directory).iterdir()
                  if p.is_file() and not p.is_symlink() and not p.name.startswith('.')
                  and p.suffix.lower() == '.json')


def create_json(directory, filename):
    path = json_path(directory, filename)
    # Exclusive creation must never overwrite an existing collection.
    with path.open('x', encoding='utf-8') as f:
        json.dump(dict(version=1, points=[]), f, ensure_ascii=False)
        f.write('\n')


def load_points(directory, filename=FILENAME):
    path = json_path(directory, filename)
    if path.is_symlink():
        raise ValueError('GPS 点文件不能是符号链接')
    if not path.exists():
        return []
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('points'), list):
        raise ValueError('无效的 gps_points.json 格式')
    points = []
    ids = set()
    for point in data['points']:
        if not isinstance(point, dict):
            raise ValueError('无效的 GPS 点记录')
        p = make_point(point.get('id'), point.get('latitude'), point.get('longitude'),
                       point.get('altitude'), point.get('note', ''))
        if p['id'] in ids:
            raise ValueError('GPS 点 ID 重复')
        ids.add(p['id'])
        points.append(p)
    return points


def save_points(directory, points, filename=FILENAME):
    path = json_path(directory, filename)
    if path.is_symlink():
        raise ValueError('GPS 点文件不能是符号链接')
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix='.gps_points-', delete=False) as f:
            tmp = Path(f.name)
            json.dump(dict(version=1, points=points), f, ensure_ascii=False, indent=2, allow_nan=False)
            f.write('\n')
        os.replace(tmp, path)
    finally:
        if tmp is not None and tmp.exists():
            tmp.unlink()


def edit_points(directory, operation, point_id='', latitude=0., longitude=0., altitude=0., note='', filename=FILENAME):
    # Read current disk contents, not an old client copy of the complete file.
    points = load_points(directory, filename)
    if operation == 'create':
        point_id = uuid.uuid4().hex
        points.append(make_point(point_id, latitude, longitude, altitude, note))
    else:
        index = next((i for i, p in enumerate(points) if p['id'] == point_id), None)
        if index is None:
            raise ValueError('GPS 点不存在，请重新加载文件夹')
        if operation == 'update':
            points[index] = make_point(point_id, latitude, longitude, altitude, note)
        elif operation == 'delete':
            points.pop(index)
        else:
            raise ValueError('未知的 GPS 点操作')
    save_points(directory, points, filename)
    return points, point_id


def create_folder(parent, name):
    if not name or name != name.strip() or name.startswith('.') or '/' in name or '\\' in name:
        raise ValueError('请输入单个有效的文件夹名称')
    directory = Path(parent) / name
    directory.mkdir()
    return directory
