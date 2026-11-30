"""Persistent, uploadable diagnostic bundle for one area-search goal."""

import json
import csv
import re
from datetime import datetime, timezone
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


class TaskLog:
    def __init__(self, root, namespace, mission_id):
        safe_namespace = re.sub(r'[^A-Za-z0-9_-]', '_', namespace)
        safe_id = re.sub(r'[^A-Za-z0-9_-]', '_', mission_id or 'unknown')[:80]
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.directory = Path(root).expanduser() / safe_namespace / f'{stamp}_{safe_id}'
        self.directory.mkdir(parents=True, exist_ok=False)
        self.archive_path = self.directory.with_suffix('.zip')
        self.events = (self.directory / 'events.jsonl').open('w', encoding='utf-8', buffering=1)
        self.imu_file = (self.directory / 'imu.csv').open('w', encoding='utf-8', newline='', buffering=65536)
        self.imu_writer = csv.writer(self.imu_file)
        self.imu_writer.writerow(('stamp_s', 'frame', 'ax', 'ay', 'az', 'gx', 'gy', 'gz',
                                  'qx', 'qy', 'qz', 'qw', 'truth_world_ax', 'truth_world_ay',
                                  'truth_world_az', 'truth_world_acc_norm'))
        self.closed = False

    def record(self, kind, **fields):
        if self.closed:
            return
        entry = {'wall_utc': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                 'kind': kind, **fields}
        self.events.write(json.dumps(entry, ensure_ascii=False, default=str) + '\n')

    def write_json(self, filename, value):
        (self.directory / filename).write_text(
            json.dumps(value, ensure_ascii=False, indent=2, default=str) + '\n', encoding='utf-8')

    def record_imu(self, stamp_s, frame, acc, gyro, orientation, world_acc):
        if self.closed:
            return
        self.imu_writer.writerow((stamp_s, frame, *acc, *gyro, *orientation,
                                  *(world_acc if world_acc is not None else ('', '', '')),
                                  sum(value*value for value in world_acc)**0.5
                                      if world_acc is not None else ''))

    def flush(self):
        if not self.closed:
            self.imu_file.flush()

    def finish(self, summary):
        if self.closed:
            return self.archive_path
        self.record('terminal', **summary)
        self.events.close()
        self.imu_file.close()
        self.closed = True
        self.write_json('summary.json', {**summary, 'archive': str(self.archive_path)})
        with ZipFile(self.archive_path, 'w', compression=ZIP_DEFLATED) as archive:
            for name in ('task.json', 'parameters.yaml', 'events.jsonl', 'imu.csv',
                         'engine.log', 'summary.json'):
                source = self.directory / name
                if source.exists():
                    archive.write(source, arcname=name)
        return self.archive_path
