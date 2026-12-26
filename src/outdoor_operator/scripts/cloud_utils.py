"""XYZ-only bounded display clouds. No changes to localization or obstacle inputs."""
import math
import os
from pathlib import Path
import numpy as np

MAX_PCD_BYTES = 8 * 1024 * 1024 * 1024  # same streaming limit as map_store
MAX_PCD_POINTS = 500_000_000


def sample_xyz(msg, limit):
    if msg.width * msg.height <= 0 or msg.point_step <= 0 or msg.row_step < msg.width * msg.point_step:
        return np.empty((0, 3), dtype='<f4')
    if msg.row_step * msg.height > len(msg.data):
        raise ValueError('Truncated PointCloud2')
    fields = {f.name: f for f in msg.fields}
    endian = '>' if msg.is_bigendian else '<'
    formats, offsets = [], []
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.datatype not in (7, 8) or field.count != 1:
            raise ValueError('Unsupported XYZ field type')
        fmt = endian + ('f4' if field.datatype == 7 else 'f8')
        if field.offset + np.dtype(fmt).itemsize > msg.point_step:
            raise ValueError('Invalid XYZ offset')
        formats.append(fmt)
        offsets.append(field.offset)
    dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=formats, offsets=offsets,
                          itemsize=msg.point_step))
    view = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))
    total = msg.width * msg.height
    indices = np.arange(0, total, max(1, math.ceil(total / limit)), dtype=np.int64)
    points = view[indices // msg.width, indices % msg.width]
    xyz = np.column_stack([points[k] for k in ('x', 'y', 'z')]).astype('<f4')
    return xyz[np.isfinite(xyz).all(axis=1)]


def read_pcd(path, limit=100000):
    """PCL binary and ASCII XYZ/XYZI; explicitly reject binary_compressed."""
    path = Path(path)
    if path.stat().st_size > MAX_PCD_BYTES:
        raise ValueError('PCD too large for preview')
    meta = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline(8192)
            if not line or stream.tell() > 65536:
                raise ValueError('Invalid PCD header')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            meta[parts[0].upper()] = parts[1:]
            if parts[0].upper() == 'DATA':
                break
        names = meta['FIELDS']
        sizes = list(map(int, meta['SIZE']))
        types = meta['TYPE']
        counts = list(map(int, meta.get('COUNT', ['1'] * len(names))))
        n = int(meta['POINTS'][0])
        if (not 0 < n <= MAX_PCD_POINTS or len(set(names)) != len(names)
                or not len(names) == len(sizes) == len(types) == len(counts)
                or any(c <= 0 or c > 64 for c in counts)
                or not all(k in names and counts[names.index(k)] == 1 for k in ('x', 'y', 'z'))):
            raise ValueError('Invalid PCD field layout')
        step = max(1, math.ceil(n / limit))
        if meta['DATA'] == ['binary']:
            formats = []
            for typ, size, count in zip(types, sizes, counts):
                if typ not in ('F', 'I', 'U') or size not in (1, 2, 4, 8) or (typ == 'F' and size not in (4, 8)):
                    raise ValueError('Unsupported PCD datatype')
                dt = np.dtype('<' + typ.lower() + str(size))
                formats.append(dt if count == 1 else (dt, (count,)))
            dtype = np.dtype(list(zip(names, formats)))
            if n * dtype.itemsize > path.stat().st_size - stream.tell():
                raise ValueError('Truncated PCD payload')
            view = np.memmap(path, dtype=dtype, mode='r', offset=stream.tell(), shape=(n,))
            points = view[::step]
            xyz = np.column_stack([points[k] for k in ('x', 'y', 'z')]).astype('<f4')
        elif meta['DATA'] == ['ascii']:
            cols = [sum(counts[:names.index(k)]) for k in ('x', 'y', 'z')]
            out = []
            for i in range(n):
                line = stream.readline(65536)
                if not line:
                    raise ValueError('Truncated ASCII PCD')
                if i % step == 0:
                    values = line.split()
                    out.append([float(values[c]) for c in cols])
            xyz = np.asarray(out, dtype='<f4')
        else:
            raise ValueError('PCD preview supports binary/ASCII; compressed input needs conversion')
    return xyz[np.isfinite(xyz).all(axis=1)]

