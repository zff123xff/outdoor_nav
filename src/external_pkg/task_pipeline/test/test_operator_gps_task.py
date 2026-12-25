"""Operator and external clients now share the public Task topic."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

from sensor_msgs.msg import NavSatFix
from task_interfaces.action import MultiPoint
from task_interfaces.msg import Task
from task_pipeline.dispatcher import PipelineDispatcher


def state():
    return NS(current=None, _pending_finish=None, _ownership_error='',
              goal_handle=None, sending=False, emit=Mock(),
              publish_status=Mock(), fix=None, ns='robot_1',
              cancel_pending=None, get_parameter=lambda _: NS(value=30.0))


def request():
    return MultiPoint.Goal(task_id='145',
                           waypoints=[NavSatFix(latitude=30.8135576, longitude=120.8344712, altitude=9.7)])


def test_topic_141_dispatches_one_round_trip_and_blocks_second_task():
    node = state()
    task = Task(task_id=141, mission_seq_id=57, waypoints=[30.,120.,9.,30.001,120.001,9.])
    PipelineDispatcher.receive(node, task)
    assert node.current is task
    competing = Task(task_id=140, mission_seq_id=58, waypoints=[30.,120.,9.])
    PipelineDispatcher.receive(node, competing)
    assert node.current is task
    node.emit.assert_called_with('rejected', competing, message='another task is still active')
    node.action_clients = {'patrol_line': Mock()}
    node.feedback = Mock()
    node.accepted = Mock()
    PipelineDispatcher.pump(node)
    goal = node.action_clients['patrol_line'].send_goal_async.call_args.args[0]
    assert goal.max_laps == 1
    assert goal.start_point.latitude == task.waypoints[0]
    assert goal.end_point.latitude == task.waypoints[3]


def test_scoped_cancel_and_legacy_wildcard():
    node = state()
    node.current = Task(task_id=141, mission_seq_id=57)
    node.goal_handle = NS(accepted=True, cancel_goal_async=Mock())
    PipelineDispatcher.cancel(node, Task(task_id=141, mission_seq_id=58, cancel=True))
    node.goal_handle.cancel_goal_async.assert_not_called()
    PipelineDispatcher.cancel(node, Task(task_id=141, mission_seq_id=57, cancel=True))
    node.goal_handle.cancel_goal_async.assert_called_once()
    PipelineDispatcher.cancel(node, Task(task_id=141, cancel=True))
    assert node.goal_handle.cancel_goal_async.call_count == 2


def test_events_include_sequence_without_changing_task_id():
    import json
    node = NS(events=Mock())
    PipelineDispatcher.emit(node, 'accepted', Task(task_id=141, mission_seq_id=57))
    data = json.loads(node.events.publish.call_args.args[0].data)
    assert data == {'event':'accepted', 'task_id':'141', 'mission_seq_id':57, 'cancel':False}


def test_multi_point_waits_for_success_before_next_and_stops_on_failure(monkeypatch):
    import asyncio
    from task_pipeline import multi_point_executor as module

    async def run():
        monkeypatch.setattr(module, 'Future', asyncio.Future)
        req = request()
        req.waypoints.extend([NavSatFix(latitude=30.2, longitude=120.2, altitude=1.),
                              NavSatFix(latitude=30.3, longitude=120.3, altitude=1.)])
        handle = NS(request=req, is_cancel_requested=False, publish_feedback=Mock(),
                    succeed=Mock(), abort=Mock(), canceled=Mock())
        node = NS(active=None, busy=True, child=None)
        running = asyncio.create_task(module.MultiPointExecutor.execute(node, handle))
        await asyncio.sleep(0)
        assert node.pending[0].target == req.waypoints[0]
        assert not running.done()
        node.waiter.set_result(True)
        await asyncio.sleep(0)
        assert node.pending[0].target == req.waypoints[1]
        node.waiter.set_result(False)
        result = await running
        assert not result.success
        assert 'waypoint 2' in result.message
        handle.abort.assert_called_once()
        handle.succeed.assert_not_called()
        assert node.pending is None

    asyncio.run(run())
