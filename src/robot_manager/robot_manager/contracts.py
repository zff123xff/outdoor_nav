"""Pure helpers for safe project paths, map bundles and road-network documents."""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def resolve_project_path(project_root: str | Path, relative_path: str, *, must_exist: bool = False) -> Path:
    root = Path(project_root).expanduser().resolve(strict=True)
    raw = Path(relative_path or '.')
    if raw.is_absolute():
        raise ValueError('paths must be relative to the configured project root')
    candidate = (root / raw).resolve(strict=must_exist)
    try:
        candidate.relative_to(root)
    except ValueError:
        raise ValueError('path escapes the configured project root') from None
    return candidate


def list_map_entries(project_root: str | Path, relative_directory: str) -> dict[str, list[str]]:
    directory = resolve_project_path(project_root, relative_directory, must_exist=True)
    if not directory.is_dir():
        raise ValueError('selected path is not a directory')
    result = {'directories': [], 'pcd_files': [], 'tomogram_files': [], 'yaml_files': []}
    for entry in sorted(directory.iterdir(), key=lambda item: item.name.casefold()):
        try:
            resolved = entry.resolve(strict=True)
            resolved.relative_to(Path(project_root).expanduser().resolve(strict=True))
        except (OSError, ValueError, RuntimeError):
            continue
        if resolved.is_dir():
            result['directories'].append(entry.name)
        elif resolved.is_file():
            suffix = entry.suffix.lower()
            if suffix == '.pcd':
                result['pcd_files'].append(entry.name)
            elif suffix == '.pickle':
                result['tomogram_files'].append(entry.name)
            elif suffix in ('.yaml', '.yml'):
                result['yaml_files'].append(entry.name)
    return result


def validate_road_graph(document: str | dict[str, Any]) -> dict[str, Any]:
    if isinstance(document, str) and len(document.encode('utf-8')) > 4_000_000:
        raise ValueError('road network JSON exceeds the 4 MB limit')
    graph = json.loads(document) if isinstance(document, str) else document
    if not isinstance(graph, dict) or graph.get('version') != 1:
        raise ValueError('road network must be a version 1 object')
    frame_id = graph.get('frame_id', '')
    if not isinstance(frame_id, str) or not frame_id or frame_id.startswith('/'):
        raise ValueError('frame_id must be a nonempty relative TF frame')
    nodes = graph.get('nodes')
    edges = graph.get('edges')
    if not isinstance(nodes, list) or not isinstance(edges, list):
        raise ValueError('nodes and edges must be arrays')
    if len(nodes) > 10000 or len(edges) > 50000:
        raise ValueError('road network exceeds the configured size limit')
    ids: set[str] = set()
    for node in nodes:
        if not isinstance(node, dict):
            raise ValueError('each node must be an object')
        node_id = node.get('id')
        if not isinstance(node_id, str) or not node_id or node_id in ids:
            raise ValueError('node ids must be unique nonempty strings')
        ids.add(node_id)
        for key in ('x', 'y', 'z'):
            value = node.get(key, 0.0)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'node {node_id} has an invalid {key}')
        if not isinstance(node.get('attributes', {}), dict):
            raise ValueError(f'node {node_id} attributes must be an object')
    edge_ids: set[str] = set()
    for edge in edges:
        if not isinstance(edge, dict):
            raise ValueError('each edge must be an object')
        edge_id = edge.get('id')
        source, target = edge.get('from'), edge.get('to')
        if not isinstance(edge_id, str) or not edge_id or edge_id in edge_ids:
            raise ValueError('edge ids must be unique nonempty strings')
        edge_ids.add(edge_id)
        if (not isinstance(source, str) or not isinstance(target, str) or
                source not in ids or target not in ids or source == target):
            raise ValueError(f'edge {edge_id} references invalid endpoints')
        width = edge.get('width_m', 1.0)
        speed = edge.get('speed_limit_mps', 0.0)
        if isinstance(width, bool) or not isinstance(width, (int, float)) or not math.isfinite(width) or width <= 0:
            raise ValueError(f'edge {edge_id} width_m must be positive')
        if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed < 0:
            raise ValueError(f'edge {edge_id} speed_limit_mps must be nonnegative')
        if edge.get('direction', 'both') not in ('both', 'forward', 'reverse'):
            raise ValueError(f'edge {edge_id} direction must be both, forward or reverse')
        if not isinstance(edge.get('attributes', {}), dict):
            raise ValueError(f'edge {edge_id} attributes must be an object')
    return {'version': 1, 'frame_id': frame_id, 'nodes': nodes, 'edges': edges}


def parse_pgm(path: str | Path) -> tuple[int, int, int, list[int]]:
    raw = Path(path).read_bytes()
    offset = 0

    def token() -> bytes:
        nonlocal offset
        length = len(raw)
        while offset < length:
            if raw[offset] in b' \t\r\n':
                offset += 1
            elif raw[offset] == ord('#'):
                while offset < length and raw[offset] not in b'\r\n':
                    offset += 1
            else:
                break
        start = offset
        while offset < length and raw[offset] not in b' \t\r\n#':
            offset += 1
        if start == offset:
            raise ValueError('malformed PGM header')
        return raw[start:offset]

    magic = token()
    if magic not in (b'P2', b'P5'):
        raise ValueError('only P2 and P5 PGM images are supported')
    width, height, maxval = int(token()), int(token()), int(token())
    if width <= 0 or height <= 0 or maxval <= 0 or maxval > 65535:
        raise ValueError('invalid PGM dimensions or maxval')
    if magic == b'P2':
        values = [int(token()) for _ in range(width * height)]
    else:
        if offset >= len(raw) or raw[offset] not in b' \t\r\n':
            raise ValueError('missing PGM binary-data separator')
        if raw[offset:offset + 2] == b'\r\n':
            offset += 2
        else:
            offset += 1
        count = width * height
        if maxval < 256:
            if len(raw) - offset < count:
                raise ValueError('PGM pixel data is truncated')
            values = list(raw[offset:offset + count])
        else:
            if len(raw) - offset < count * 2:
                raise ValueError('PGM pixel data is truncated')
            values = [(raw[i] << 8) | raw[i + 1]
                      for i in range(offset, offset + count * 2, 2)]
    if any(value < 0 or value > maxval for value in values):
        raise ValueError('PGM contains a pixel outside maxval')
    return width, height, maxval, values


def occupancy_from_pgm(width: int, height: int, pixels: list[int], maxval: int,
                       negate: int, occupied_thresh: float, free_thresh: float) -> list[int]:
    if len(pixels) != width * height:
        raise ValueError('PGM pixel count does not match dimensions')
    result = [0] * (width * height)
    for map_y in range(height):
        image_y = height - 1 - map_y
        for x in range(width):
            color = pixels[image_y * width + x] / maxval
            probability = color if negate else 1.0 - color
            if probability > occupied_thresh:
                value = 100
            elif probability < free_thresh:
                value = 0
            else:
                value = -1
            result[map_y * width + x] = value
    return result


def pgm_from_occupancy(width: int, height: int, data: list[int], negate: int = 0,
                       maxval: int = 255) -> list[int]:
    if len(data) != width * height:
        raise ValueError('occupancy data count does not match dimensions')
    pixels = [0] * len(data)
    for map_y in range(height):
        image_y = height - 1 - map_y
        for x in range(width):
            value = int(data[map_y * width + x])
            if value < 0:
                color = maxval // 2
            else:
                probability = max(0.0, min(1.0, value / 100.0))
                color = round(probability * maxval) if negate else round((1.0 - probability) * maxval)
            pixels[image_y * width + x] = color
    return pixels


def encode_pgm(width: int, height: int, maxval: int, pixels: list[int]) -> bytes:
    if len(pixels) != width * height:
        raise ValueError('PGM pixel count does not match dimensions')
    header = f'P5\n{width} {height}\n{maxval}\n'.encode('ascii')
    if maxval < 256:
        return header + bytes(max(0, min(maxval, int(value))) for value in pixels)
    payload = bytearray()
    for value in pixels:
        value = max(0, min(maxval, int(value)))
        payload.extend(((value >> 8) & 0xff, value & 0xff))
    return header + bytes(payload)
