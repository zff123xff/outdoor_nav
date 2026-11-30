import json
from zipfile import ZipFile

from co_search_nav.task_logging import TaskLog


def test_task_log_preserves_each_mission_and_packages_diagnostics(tmp_path):
    first = TaskLog(tmp_path, 'robot_1', 'mission/one')
    first.record('state', state='planning', observed_ratio=0.4)
    first.record_imu(1.005, 'robot_1/livox_imu_frame', (0, 0, 9.8), (0, 0, 0),
                     (0, 0, 0, 1), (0, 0, 0))
    (first.directory / 'engine.log').write_text('native plan diagnostics\n')
    archive = first.finish({'state': 'failed', 'reason': 'controller aborted'})

    with ZipFile(archive) as bundle:
        assert set(bundle.namelist()) == {'events.jsonl', 'imu.csv', 'engine.log', 'summary.json'}
        events = [json.loads(line) for line in bundle.read('events.jsonl').decode().splitlines()]
        assert [event['kind'] for event in events] == ['state', 'terminal']
        assert bundle.read('engine.log') == b'native plan diagnostics\n'
        assert 'robot_1/livox_imu_frame' in bundle.read('imu.csv').decode()
        assert json.loads(bundle.read('summary.json'))['archive'] == str(archive)

    second = TaskLog(tmp_path, 'robot_1', 'mission/one')
    assert second.archive_path != archive
    assert archive.exists()
    second.finish({'state': 'completed'})
