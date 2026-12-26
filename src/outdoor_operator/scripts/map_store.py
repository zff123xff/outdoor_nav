"""Bounded map I/O; edited maps are new versions, never overwrite the active map."""
import base64
import hashlib
import math
from pathlib import Path
import re
import shutil
import tempfile
import uuid

import numpy as np
from PIL import Image
import yaml

MAX_CELLS = 1_000_000
MAX_FILE_BYTES = 32 * 1024 * 1024
MAX_PCD_BYTES = 512 * 1024 * 1024
MAX_STREAM_PCD_BYTES = 8 * 1024 * 1024 * 1024
MAX_MAPS = 500


def resolve_map_root(workspace, configured=''):
    """Default to the project itself; an explicit narrower root remains optional."""
    workspace = Path(workspace).resolve(strict=True)
    if not workspace.is_dir():
        raise ValueError('Workspace must be a directory')
    root = (workspace / configured).resolve(strict=True) if configured else workspace
    root.relative_to(workspace)
    if not root.is_dir():
        raise ValueError('Map browsing root must be a directory')
    return root


def within(root, value):
    root = Path(root).resolve(strict=True)
    raw = Path(str(value))
    if raw.is_absolute() or '..' in raw.parts:
        raise ValueError('Use a path relative to map root, without ..')
    path = root
    for part in raw.parts:
        path = path / part
        if path.is_symlink():
            raise ValueError('Map path must not contain symbolic links')
    path = path.resolve()
    path.relative_to(root)
    return path


def map_pcd(directory):
    for name in ('optimized_map.pcd', 'map.pcd', 'static_map.pcd'):
        p = directory / name
        if p.is_file() and not p.is_symlink():
            return p
    files = sorted(p for p in directory.glob('*.pcd') if p.is_file() and not p.is_symlink())
    return files[0] if len(files) == 1 else None


def list_maps(root):
    root = Path(root).resolve(strict=True)
    result = []
    for directory in sorted(root.iterdir()):
        if not directory.is_dir() or directory.is_symlink() or directory.name.startswith('.'):
            continue
        pcd = map_pcd(directory)
        grid = directory / 'map.yaml'
        if pcd or (grid.is_file() and not grid.is_symlink()):
            result.append({'directory': directory.name, 'pcd': pcd.name if pcd else '',
                           'grid': grid.is_file() and not grid.is_symlink(),
                           'tomograms': sorted(p.name for p in directory.glob('*.pickle')
                                               if p.is_file() and not p.is_symlink())[:20]})
        if len(result) >= MAX_MAPS:
            break
    return result


def _regular(root, path, max_bytes):
    path = Path(path)
    if path.is_symlink():
        raise ValueError('Symbolic links are not supported for map files')
    path = path.resolve(strict=True)
    path.relative_to(Path(root).resolve(strict=True))
    if not path.is_file() or path.stat().st_size > max_bytes:
        raise ValueError('Invalid or oversized map file')
    return path


def read_grid(root, directory):
    root = Path(root).resolve(strict=True)
    directory = within(root, directory)
    config = _regular(directory, directory / 'map.yaml', 65536)
    raw = config.read_bytes()
    meta = yaml.safe_load(raw)
    if not isinstance(meta, dict) or meta.get('mode', 'trinary') != 'trinary':
        raise ValueError('Only trinary map.yaml grids can be edited')
    res = float(meta['resolution'])
    origin = [float(x) for x in meta['origin']]
    free, occupied = float(meta.get('free_thresh', .196)), float(meta.get('occupied_thresh', .65))
    negate = int(meta.get('negate', 0))
    if (not math.isfinite(res) or res <= 0 or len(origin) != 3
            or not all(math.isfinite(x) for x in origin)
            or not 0 <= free < occupied <= 1 or negate not in (0, 1)):
        raise ValueError('Invalid map metadata')
    image = _regular(directory, directory / str(meta['image']), MAX_FILE_BYTES)
    # Hash image bytes and metadata before decoding; no stale editor writes.
    contents = image.read_bytes()
    import io
    with Image.open(io.BytesIO(contents)) as im:
        width, height = im.size
        if width <= 0 or height <= 0 or width * height > MAX_CELLS:
            raise ValueError('Grid exceeds editor cell limit')
        if im.mode != 'L' or 'transparency' in im.info:
            raise ValueError('Editing requires an opaque 8-bit grayscale map; convert first')
        pixels = np.asarray(im, dtype=np.float64)
    probability = pixels / 255 if negate else 1 - pixels / 255
    # Raster order (top-left origin); world conversion is explicit in the UI.
    cells = np.full((height, width), 255, np.uint8)
    cells[probability < free] = 0
    cells[probability > occupied] = 100
    mask = np.zeros((height, width), dtype=np.uint8)
    mask_bytes = b''
    if (directory / 'keepout.pgm').exists():
        mask_path = _regular(directory, directory / 'keepout.pgm', MAX_FILE_BYTES)
        mask_bytes = mask_path.read_bytes()
        with Image.open(io.BytesIO(mask_bytes)) as im:
            if im.size != (width, height):
                raise ValueError('Keepout dimensions differ from map')
            mask = (np.asarray(im.convert('L')) <= 20).astype(np.uint8)
    graph_bytes = b''
    for name in ('net.yaml', 'road_network.json'):
        if (directory / name).exists():
            graph_bytes = _regular(directory, directory / name, 4_000_000).read_bytes()
            break
    digest = hashlib.sha256(raw + b'\0' + contents + b'\0' + mask_bytes + b'\0' + graph_bytes).hexdigest()
    return dict(directory=directory.relative_to(root).as_posix(), width=width, height=height, resolution=res,
                origin=origin, revision=digest, cells=base64.b64encode(cells.tobytes()).decode(),
                mask=base64.b64encode(mask.tobytes()).decode(), yaml_text=raw.decode())


def decode_cells(encoded, count, allowed):
    if not isinstance(encoded, str) or len(encoded) > 4 * ((count + 2) // 3):
        raise ValueError('Invalid raster payload size')
    raw = base64.b64decode(encoded, validate=True)
    if len(raw) != count:
        raise ValueError('Raster size does not match map dimensions')
    values = np.frombuffer(raw, np.uint8)
    if not np.isin(values, allowed).all():
        raise ValueError('Invalid raster cell values')
    return values.copy()


def _write_pgm(path, width, height, pixels):
    with path.open('wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode())
        f.write(pixels.tobytes())


def save_grid(root, directory, revision, cells, mask, name, origin=None, graph_json=''):
    root = Path(root).resolve(strict=True)
    grid = read_grid(root, directory)
    if grid['revision'] != revision:
        raise ValueError('Source map changed; reload before saving')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', name):
        raise ValueError('Use a new map name with letters, digits, underscore or dash')
    source = within(root, directory)
    if source == root:
        raise ValueError('Choose a map bundle below the map root')
    dest = source.parent / name
    dest.relative_to(root)
    if dest.exists() or dest.is_symlink():
        raise ValueError('Map name already exists; overwriting is disabled')
    count = grid['width'] * grid['height']
    data = decode_cells(cells, count, [0, 100, 255])
    keepout = decode_cells(mask, count, [0, 1])
    # NavFn does not consume a standalone mask in the current launch.
    # Bake keepout into a NEW occupancy grid as lethal cells as well as export mask.
    data[keepout == 1] = 100
    pixels = np.full(count, 205, np.uint8)
    pixels[data == 0] = 254
    pixels[data == 100] = 0
    new_origin = grid['origin'] if origin is None else [float(v) for v in origin]
    if len(new_origin) != 3 or not all(math.isfinite(v) for v in new_origin):
        raise ValueError('Invalid edited map origin')
    changed_origin = any(abs(a-b) > 1e-8 for a,b in zip(new_origin, grid['origin']))
    staging = dest.parent / ('.operator-' + uuid.uuid4().hex)
    staging.mkdir(mode=0o700)
    try:
        meta = dict(image='map.pgm', mode='trinary', resolution=grid['resolution'],
                    origin=new_origin, negate=0, occupied_thresh=.65, free_thresh=.196)
        _write_pgm(staging / 'map.pgm', grid['width'], grid['height'], pixels)
        (staging / 'map.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
        _write_pgm(staging / 'keepout.pgm', grid['width'], grid['height'],
                   np.where(keepout == 1, 0, 255).astype(np.uint8))
        (staging / 'keepout.yaml').write_text(yaml.safe_dump(dict(meta, image='keepout.pgm'),
                                                            sort_keys=False))
        pcd = map_pcd(source) if not changed_origin else None
        if pcd:
            pcd = _regular(source, pcd, MAX_PCD_BYTES)
            shutil.copy2(pcd, staging / 'optimized_map.pcd')
            if (source / 'metadata.txt').is_file():
                shutil.copy2(_regular(source, source / 'metadata.txt', 65536),
                             staging / 'metadata.txt')
        if graph_json:
            from contracts import validate_road_graph
            import json
            doc = json.loads(graph_json)
            if 'net_meta' in doc:
                from road_network_io import from_json, save_net
                save_net(staging / 'net.yaml',from_json(doc))
            else:
                graph = validate_road_graph(doc)
                (staging / 'road_network.json').write_text(json.dumps(graph, ensure_ascii=False, indent=2, allow_nan=False))
        elif not changed_origin and (source / 'net.yaml').is_file():
            shutil.copy2(_regular(source, source / 'net.yaml', 4_000_000), staging / 'net.yaml')
        elif not changed_origin and (source / 'road_network.json').is_file():
            shutil.copy2(_regular(source, source / 'road_network.json', 4_000_000),
                         staging / 'road_network.json')
        if read_grid(root, directory)['revision'] != revision:
            raise ValueError('Source map changed during save')
        # Linux renameat2 with RENAME_NOREPLACE: never overwrite even an empty
        # directory created by another writer.
        import ctypes
        import os
        libc = ctypes.CDLL(None, use_errno=True)
        if not hasattr(libc, 'renameat2'):
            raise RuntimeError('Atomic no-replace rename unavailable on this system')
        if libc.renameat2(-100, os.fsencode(staging), -100, os.fsencode(dest), 1):
            err = ctypes.get_errno()
            raise OSError(err, os.strerror(err), str(dest))
    except Exception:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return {'directory': dest.relative_to(root).as_posix(), 'width': grid['width'], 'height': grid['height'],
            'keepout_cells': int(np.sum(keepout)), 'pcd_copied': bool(pcd)}

