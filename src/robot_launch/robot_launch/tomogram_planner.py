"""ComputePathToPose action server backed by a PCT layered tomogram."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionServer
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from robot_launch.tomogram_map import TomogramMap


class TomogramPlanner(Node):
    def __init__(self):
        super().__init__('tomogram_planner')
        path = self.declare_parameter('tomogram_path', '').value
        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.robot_frame = self.declare_parameter('robot_base_frame', 'base_link').value
        step = self.declare_parameter('max_step_m', 0.20).value
        base_height = self.declare_parameter('base_height_m', 0.5).value
        if not path:
            raise ValueError('tomogram_path is required')
        self.tomogram = TomogramMap(path, max_step_m=step, base_height_m=base_height)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.server = ActionServer(self, ComputePathToPose, 'compute_path_to_pose',
                                   execute_callback=self.execute)
        self.get_logger().info('Loaded %s with %d layers' % (path, self.tomogram.shape[0]))

    def execute(self, goal_handle):
        result = ComputePathToPose.Result()
        start_time = time.monotonic()
        try:
            request = goal_handle.request
            if request.planner_id not in ('', 'Tomogram'):
                raise ValueError('unsupported planner_id: ' + request.planner_id)
            if request.goal.header.frame_id != self.global_frame:
                raise ValueError('goal must be in ' + self.global_frame)
            if request.use_start:
                if request.start.header.frame_id != self.global_frame:
                    raise ValueError('start must be in ' + self.global_frame)
                start = request.start.pose.position
            else:
                transform = self.tf_buffer.lookup_transform(
                    self.global_frame, self.robot_frame, rclpy.time.Time(),
                    timeout=Duration(seconds=1.0))
                start = transform.transform.translation
            goal = request.goal.pose.position
            route = self.tomogram.plan((start.x, start.y, start.z),
                                       (goal.x, goal.y, goal.z))
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            stamp = self.get_clock().now().to_msg()
            path = Path()
            path.header.frame_id = self.global_frame
            path.header.stamp = stamp
            for index, (x, y, z) in enumerate(route):
                pose = PoseStamped()
                pose.header = path.header
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = z
                if index + 1 < len(route):
                    next_x, next_y, _ = route[index + 1]
                    yaw = math.atan2(next_y - y, next_x - x)
                    pose.pose.orientation.z = math.sin(yaw / 2)
                    pose.pose.orientation.w = math.cos(yaw / 2)
                else:
                    pose.pose.orientation = request.goal.pose.orientation
                path.poses.append(pose)
            result.path = path
            elapsed = time.monotonic() - start_time
            result.planning_time.sec = int(elapsed)
            result.planning_time.nanosec = int((elapsed % 1) * 1e9)
            goal_handle.succeed()
        except Exception as exc:
            self.get_logger().error('Tomogram planning failed: %s' % exc)
            goal_handle.abort()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TomogramPlanner()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
