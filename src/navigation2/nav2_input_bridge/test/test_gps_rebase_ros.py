"""Isolated synthetic origin/odom test. No controller or hardware is launched."""
import os
import subprocess
import time
import uuid

import pytest
import rclpy
from geographic_msgs.msg import GeoPointStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


# FCU origin messages may be fresh, latched from an earlier session, or
# completely unstamped. Dynamic odometry must still have a fresh timestamp.
@pytest.mark.parametrize('origin_stamp', ['fresh', 'old', 'zero'])
def test_gps_rebase(origin_stamp):
    executable = os.environ['INPUT_BRIDGE_EXECUTABLE']
    ns = 'gps_rebase_' + uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node('probe', namespace='/' + ns)
    ready, odoms, transforms = [], [], []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, 'navigation/gps_origin_ready', ready.append, latched)
    node.create_subscription(Odometry, 'odom', odoms.append, 10)
    node.create_subscription(TFMessage, '/' + ns + '/tf', transforms.append, 10)
    state = node.create_publisher(State, 'mavros/state', 10)
    origin = node.create_publisher(GeoPointStamped, 'mavros/gp_origin', latched)
    raw = node.create_publisher(Odometry, 'mavros/odom', 10)
    process = subprocess.Popen([
        executable, '--ros-args', '-r', '__ns:=/' + ns,
        '-r', '/tf:=/' + ns + '/tf', '-r', '/tf_static:=/' + ns + '/tf_static',
        '-p', 'rebase_gps_odom:=true', '-p', 'publish_base_odometry:=true',
        '-p', "local_odom_fallback_topic:=''",
        '-p', 'reference_latitude:=30.8135548',
        '-p', 'reference_longitude:=120.8344549', '-p', 'reference_altitude:=9.0',
    ])

    def wait(predicate, seconds=5, publish=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None
            if publish:
                publish()
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def send_origin(changed=False):
        msg = GeoPointStamped()
        if origin_stamp == 'fresh':
            msg.header.stamp = node.get_clock().now().to_msg()
        elif origin_stamp == 'old':
            msg.header.stamp.sec = 1
        # Leave the default zero header stamp in the zero case.
        msg.position.latitude = 30.7939518 + (0.001 if changed else 0)
        msg.position.longitude = 120.8104288
        msg.position.altitude = 9.66429405266946
        origin.publish(msg)

    def send_raw(stale=False):
        msg = Odometry()
        msg.header.stamp = node.get_clock().now().to_msg()
        if stale:
            msg.header.stamp.sec -= 10
        msg.header.frame_id = ns + '/odom'
        msg.child_frame_id = ns + '/base_link'
        msg.pose.pose.position.x = 2297.391357421875
        msg.pose.pose.position.y = 2182.172119140625
        msg.pose.pose.position.z = -0.72
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = 0.25
        raw.publish(msg)

    def sample():
        state.publish(State(connected=True))
        send_origin()
        send_raw()

    try:
        assert wait(lambda: raw.get_subscription_count() > 0 and
                    state.get_subscription_count() > 0 and origin.get_subscription_count() > 0)
        assert wait(lambda: ready and not ready[-1].data)
        assert not wait(lambda: bool(odoms), 0.3, send_raw)
        assert wait(lambda: ready and ready[-1].data and odoms and transforms, publish=sample)
        p = odoms[-1].pose.pose.position
        assert abs(p.x - 0.364191) < 0.001
        assert abs(p.y + 0.270546) < 0.001
        assert abs(p.z + 0.055706) < 0.001
        assert odoms[-1].twist.twist.linear.x == 0.25
        t = transforms[-1].transforms[0]
        assert abs(t.transform.translation.x - p.x) < 1e-6
        assert abs(t.transform.translation.z - p.z) < 1e-6
        assert node.count_publishers('mavros/set_gp_origin') == 0
        assert node.count_publishers('mavros/global_position/set_gp_origin') == 0
        # Drain any queued valid samples, then ensure stale dynamic odometry
        # is still rejected even after accepting an old or zero-stamped origin.
        wait(lambda: False, 0.2)
        count = len(odoms)
        assert not wait(lambda: len(odoms) > count, 0.3, lambda: send_raw(stale=True))
        assert wait(lambda: ready and not ready[-1].data, publish=lambda: send_origin(True))
        # Drain any samples queued before the fault and ensure no new odom.
        wait(lambda: False, 0.2)
        count = len(odoms)
        assert not wait(lambda: len(odoms) > count, 0.5, sample)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
