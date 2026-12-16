"""Local-only FollowPath failure fixture. No hardware driver or public TF topics."""
import os
import signal
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, PoseStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from nav_coordination.readiness import STATUS_QOS

root = Path(__file__).resolve().parents[1] / 'install'
ns = '/teb_fixture_' + uuid.uuid4().hex[:12]
children = []
clock = time.monotonic
log = tempfile.NamedTemporaryFile(prefix='teb-action-', delete=False)
print(log.name, ns, flush=True)


def launch(pkg, exe, *arguments):
    binary = root / pkg / 'lib' / pkg / exe
    children.append(subprocess.Popen([
        str(binary), '--ros-args', '-r', '__ns:=' + ns,
        '-r', '/tf:=' + ns + '/tf', '-r', '/tf_static:=' + ns + '/tf_static',
        *arguments], stdout=log, stderr=subprocess.STDOUT))


def wait(condition, timeout=10):
    end = clock() + timeout
    while not condition():
        if clock() > end or any(p.poll() is not None for p in children):
            raise RuntimeError(f'fixture timeout or child exit, see {log.name}')
        rclpy.spin_once(node, timeout_sec=.01)


def sample():
    stamp = node.get_clock().now().to_msg()
    frames = []
    for parent, child in [('map', 'odom'), ('odom', 'base_link')]:
        if parent == 'map' and fault:
            continue
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = stamp
        tf.transform.rotation.w = 1.
        frames.append(tf)
    transforms.publish(TFMessage(transforms=frames))
    for pub in permissions:
        pub.publish(Bool(data=True))


def record(stream, msg):
    stream.append((clock(), max(abs(x) for x in (
        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z))))


if __name__ == '__main__':
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    node = rclpy.create_node('fixture', namespace=ns, use_global_arguments=False)
    fault = False
    transforms = node.create_publisher(TFMessage, 'tf', 10)
    permissions = [node.create_publisher(Bool, 'navigation/' + key, STATUS_QOS)
                   for key in ['task_active', 'localization_ready']]
    node.create_timer(.02, sample)
    streams = [[], [], []]
    for topic, stream in zip(['cmd_vel_nav_raw', 'cmd_vel_nav', 'cmd_vel'], streams):
        node.create_subscription(Twist, topic, lambda m, s=stream: record(s, m), 100)
    config = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml')
    config.write('''/**/local_costmap:
  ros__parameters:
    global_frame: odom
    robot_base_frame: base_link
    transform_tolerance: 10.0
    rolling_window: true
    width: 8
    height: 8
    resolution: 0.1
    track_unknown_space: false
    plugins: [obstacle_layer]
    obstacle_layer:
      plugin: nav2_costmap_2d::ObstacleLayer
      observation_sources: ""
    footprint: "[[0.35,0.215],[0.35,-0.215],[-0.35,-0.215],[-0.35,0.215]]"
''')
    config.flush()
    try:
        launch('nav_coordination', 'navigation_velocity_gate')
        launch('twist_mux', 'twist_mux', '-r', 'cmd_vel_out:=cmd_vel',
               '-p', 'topics.nav.topic:=cmd_vel_nav', '-p', 'topics.nav.priority:=10',
               '-p', 'topics.nav.timeout:=0.5', '-p', 'topics.remote.topic:=cmd_vel_remote',
               '-p', 'topics.remote.priority:=20', '-p', 'topics.remote.timeout:=0.5')
        launch('nav2_controller', 'controller_server', '--params-file', config.name,
               '-r', 'cmd_vel:=cmd_vel_nav_raw', '-p', 'failure_tolerance:=5.0',
               '-p', 'FollowPath.plugin:=teb_local_planner::TebLocalPlannerROS',
               '-p', 'FollowPath.include_dynamic_obstacles:=false',
               '-p', 'FollowPath.footprint_model.type:=polygon',
               '-p', 'FollowPath.footprint_model.vertices:="[[0.35,0.215],[0.35,-0.215],[-0.35,-0.215],[-0.35,0.215]]"',
               '-p', 'FollowPath.enable_homotopy_class_planning:=false',
               '-p', 'FollowPath.max_global_plan_lookahead_dist:=3.0',
               '-p', 'FollowPath.min_obstacle_dist:=0.2')
        lifecycle = node.create_client(ChangeState, 'controller_server/change_state')
        wait(lifecycle.service_is_ready)
        for transition in [1, 3]:
            req = ChangeState.Request()
            req.transition.id = transition
            future = lifecycle.call_async(req)
            wait(future.done)
            assert future.result().success
        client = ActionClient(node, FollowPath, 'follow_path')
        wait(client.server_is_ready)
        goal = FollowPath.Goal()
        goal.path.header.frame_id = 'map'
        for i in range(31):
            pt = PoseStamped()
            pt.header.frame_id = 'map'
            pt.pose.position.x = i / 10
            pt.pose.orientation.w = 1.
            goal.path.poses.append(pt)
        sent = client.send_goal_async(goal)
        wait(sent.done)
        assert sent.result().accepted
        result = sent.result().get_result_async()
        wait(lambda: all(s and s[-1][1] > 0 for s in streams))
        fault = True
        start = clock()
        indices = [len(s) for s in streams]
        wait(lambda: all(len(s) > i and s[-1][1] == 0 for s, i in zip(streams, indices)), 2)
        wait(result.done, 8)
        end = clock()
        wait(lambda: clock() > end + .55)
        assert 2.8 < end - start < 6.0  # navigation-data timeout or controller patience
        assert result.result().status == GoalStatus.STATUS_ABORTED
        for s, i in zip(streams, indices):
            stop = next(j for j in range(i, len(s)) if s[j][1] == 0)
            assert all(v == 0 for _, v in s[stop:])
            assert s[stop][0] - start < .35
            print('first zero ms', round((s[stop][0]-start)*1000, 1), 'zeros', len(s)-stop)
        assert streams[-1][-1][0] > end + .4
        print('ABORTED after', round(end-start, 3), 's')
    finally:
        for child in children:
            child.send_signal(signal.SIGINT)
        for child in children:
            try:
                child.wait(3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        node.destroy_node()
        rclpy.shutdown()
