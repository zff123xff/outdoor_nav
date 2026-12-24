"""Operator admission shares the legacy dispatch slot without float32 conversion."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import uuid

from rclpy.action import GoalResponse
from sensor_msgs.msg import NavSatFix
from task_interfaces.action import MultiPoint
from task_interfaces.msg import Task
from task_pipeline.dispatcher import PipelineDispatcher


def state():
    return NS(current=None, _pending_finish=None, _ownership_error='', local_reserved=False,
              local_handle=None, goal_handle=None, sending=False, emit=Mock(),
              publish_status=Mock(), cancel=Mock(), fix=None,
              get_parameter=lambda _: NS(value=30.0))


def request():
    return MultiPoint.Goal(task_id=uuid.uuid4().hex,
                           waypoints=[NavSatFix(latitude=30.8135576, longitude=120.8344712, altitude=9.7)])


def test_reserved_operator_goal_blocks_legacy_and_other_operator_goals():
    node = state()
    assert PipelineDispatcher.accept_local(node, request()) == GoalResponse.ACCEPT
    assert PipelineDispatcher.accept_local(node, request()) == GoalResponse.REJECT
    legacy = Task(task_id=140, waypoints=[30.,120.,9.])
    PipelineDispatcher.receive(node, legacy)
    assert node.current is None
    node.emit.assert_called_with('rejected', legacy, message='another task is still active')
    PipelineDispatcher.receive(node, Task(task_id=140, cancel=True))
    node.cancel.assert_not_called()


def test_legacy_owner_blocks_local_and_invalid_coordinates_rejected():
    node = state()
    node.current = Task(task_id=141, waypoints=[30.,120.,9.,30.,120.,9.])
    assert PipelineDispatcher.accept_local(node, request()) == GoalResponse.REJECT
    node.current = None
    invalid = request()
    invalid.waypoints[0].latitude = 91.
    assert PipelineDispatcher.accept_local(node, invalid) == GoalResponse.REJECT
    assert not node.local_reserved


def test_dispatch_preserves_double_precision_and_order():
    node = state()
    req = request()
    req.waypoints.append(NavSatFix(latitude=30.813595, longitude=120.8345539, altitude=9.8))
    points = [value for p in req.waypoints for value in (p.latitude, p.longitude, p.altitude)]
    node.current = NS(task_id=145, waypoints=points)
    node.local_handle = NS(request=req)
    node.action_clients = {'multi_point': Mock()}
    node.action_clients['multi_point'].server_is_ready.return_value = True
    node.feedback = Mock()
    node.accepted = Mock()
    node.ownership_error = Mock()
    PipelineDispatcher.pump(node)
    goal = node.action_clients['multi_point'].send_goal_async.call_args.args[0]
    assert goal.task_id == req.task_id
    assert [(p.latitude,p.longitude,p.altitude) for p in goal.waypoints] == [
        (p.latitude,p.longitude,p.altitude) for p in req.waypoints]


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
