"""Correlated navigation Action client shared by tasks and waypoint queues."""
import time
import math
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


def navigation_parameters(path):
    """Keep projected task coordinates in the active planner's reference frame."""
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    bridge = data['nav2_input_bridge']['ros__parameters']
    values = {key: float(bridge[key]) for key in
              ('reference_latitude', 'reference_longitude', 'reference_altitude')}
    # The projection's frame is not necessarily the planner's global map frame.
    values['global_frame'] = bridge.get('goal_output_frame', 'map')
    values['map_from_enu'] = list(map(float,bridge.get('map_from_enu',[0.,0.,0.,0.])))
    return values


class NavigationClient:
    def __init__(self, node, frame=None, strict_ownership=False):
        self.node = node
        self.strict_ownership = strict_ownership
        self.uncertain = False
        if not node.has_parameter('navigation_action'):
            node.declare_parameter('navigation_action', 'navigate_to_pose')
        self.client = ActionClient(node, NavigateToPose, node.get_parameter('navigation_action').value)
        namespace = node.get_namespace().strip('/')
        if not node.has_parameter('global_frame'):
            node.declare_parameter('global_frame', 'map')
        raw_frame = frame or node.get_parameter('global_frame').value
        self.frame = raw_frame.strip('/')
        if namespace and not self.frame.startswith(namespace+'/'):
            self.frame = namespace+'/'+self.frame
        self.generation = 0
        self.handle = None
        self.pending = None
        self.responses = set()
        self.retiring = []
        self.result_future = None
        self.timer = node.create_timer(0.1, self._pump)

    def send(self, position, done, heading=0.0):
        self.cancel()
        self.generation += 1
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(position[0])
        goal.pose.pose.position.y = float(position[1])
        goal.pose.pose.position.z = float(position[2])
        goal.pose.pose.orientation.z = math.sin(heading / 2.0)
        goal.pose.pose.orientation.w = math.cos(heading / 2.0)
        self.pending = (self.generation, goal, done, time.monotonic()+10.0)
        self._pump()

    def cancel(self):
        self.generation += 1
        self.pending = None
        if self.handle is not None:
            try:
                self.handle.cancel_goal_async()
                if self.result_future is not None:
                    self.retiring.append(self.result_future)
                elif self.strict_ownership:
                    self._uncertain('missing navigation result future')
                self.handle = None
            except Exception as error:
                if not self.strict_ownership:
                    raise
                self._uncertain(error)

    def drained(self):
        # A canceled goal remains owned until the navigation Action is terminal.
        self._prune_retiring()
        return not (self.responses or self.retiring or self.handle or self.pending or self.uncertain)

    def _prune_retiring(self):
        pending = []
        for future in self.retiring:
            if not future.done():
                pending.append(future)
            elif self.strict_ownership:
                try:
                    if future.result().status not in (4, 5, 6):
                        raise RuntimeError('non-terminal canceled navigation result')
                except Exception as error:
                    self._uncertain(error)
        self.retiring = pending

    def _uncertain(self, error):
        if not self.uncertain:
            self.node.get_logger().error(f'Navigation ownership uncertain; restart navigation: {error}')
        self.uncertain = True

    def _pump(self):
        if self.pending is None:
            return
        generation, goal, done, deadline = self.pending
        self._prune_retiring()
        if self.uncertain:
            return
        if self.responses or self.retiring or not self.client.server_is_ready():
            if time.monotonic() >= deadline:
                self.pending = None
                self.node.get_logger().error('Navigation Action unavailable; task failed without claiming arrival')
                done(GoalStatus.STATUS_ABORTED)
            return
        self.pending = None
        try:
            future = self.client.send_goal_async(goal)
        except Exception as error:
            self.node.get_logger().error(f'Navigation request failed: {error}')
            if self.strict_ownership:
                self._uncertain(error)
            else:
                done(GoalStatus.STATUS_ABORTED)
            return
        self.responses.add(generation)

        def accepted(response):
            self.responses.discard(generation)
            try:
                handle = response.result()
            except Exception as error:
                if self.strict_ownership:
                    self._uncertain(error)
                elif generation == self.generation:
                    self.node.get_logger().error(f'Navigation request failed: {error}')
                    done(GoalStatus.STATUS_ABORTED)
                return
            if generation != self.generation:
                if handle.accepted:
                    try:
                        handle.cancel_goal_async()
                        self.retiring.append(handle.get_result_async())
                    except Exception as error:
                        if not self.strict_ownership:
                            raise
                        self._uncertain(error)
                return
            if not handle.accepted:
                done(GoalStatus.STATUS_ABORTED)
                return
            self.handle = handle
            self.result_future = None
            try:
                result = handle.get_result_async()
                self.result_future = result
            except Exception as error:
                if not self.strict_ownership:
                    raise
                self._uncertain(error)
                self.cancel()
                return

            def completed(response):
                if generation != self.generation:
                    return
                try:
                    status = response.result().status
                    if self.strict_ownership and status not in (4, 5, 6):
                        raise RuntimeError('non-terminal navigation result')
                except Exception as error:
                    if self.strict_ownership:
                        self._uncertain(error)
                        self.cancel()
                        return
                    self.node.get_logger().error(f'Navigation result failed: {error}')
                    status = GoalStatus.STATUS_ABORTED
                self.handle = None
                done(status)
            result.add_done_callback(completed)
        future.add_done_callback(accepted)
