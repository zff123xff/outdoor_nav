"""Rotating CSV writer used by slam_debug_recorder.

Pure Python (no ROS imports). Rows are flushed as they arrive so a crash or
power loss loses at most the last few lines, and each file is rolled over to
``<name>.0001.csv`` once it reaches ``max_bytes``.
"""

from __future__ import annotations

import math
import os


def format_value(value):
    """Render one CSV cell.

    None/non-finite numbers become empty cells. Booleans become 1/0 so the
    analysis tools can parse every column as a number without special cases.
    """
    if value is None:
        return ''
    if isinstance(value, bool):
        return '1' if value else '0'
    if isinstance(value, float):
        if not math.isfinite(value):
            return ''
        # repr() round-trips the float exactly, so sub-millisecond PTP stamps
        # are not silently truncated.
        return repr(value)
    return str(value)


class RotatingCsvWriter:
    """Append-only CSV writer with header, flush-per-row and size rotation."""

    def __init__(self, base_path, header, max_bytes=200 * 1024 * 1024,
                 flush_each_row=True):
        base_path = os.path.abspath(os.path.expanduser(base_path))
        self.base = base_path[:-4] if base_path.endswith('.csv') else base_path
        self.header = list(header)
        self.max_bytes = max(0, int(max_bytes))
        self.flush_each_row = bool(flush_each_row)
        self.index = 0
        self.rows = 0
        self.files = []
        self._file = None
        os.makedirs(os.path.dirname(self.base), exist_ok=True)
        self._open()

    def _current_path(self):
        if self.index == 0:
            return self.base + '.csv'
        return '%s.%04d.csv' % (self.base, self.index)

    def _open(self):
        path = self._current_path()
        self._file = open(path, 'a', encoding='utf-8', newline='')
        if os.path.getsize(path) == 0:
            self._file.write(','.join(self.header) + '\n')
            self._file.flush()
        self.files.append(path)

    def write(self, values):
        values = list(values)
        if len(values) != len(self.header):
            raise ValueError(
                'row has %d columns, header has %d' %
                (len(values), len(self.header)))
        self._file.write(','.join(format_value(v) for v in values) + '\n')
        self.rows += 1
        if self.flush_each_row:
            self._file.flush()
        if self.max_bytes and self._file.tell() >= self.max_bytes:
            self._roll()

    def _roll(self):
        self._file.flush()
        self._file.close()
        self.index += 1
        self._open()

    def flush(self):
        if self._file is not None:
            self._file.flush()

    def close(self):
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False
