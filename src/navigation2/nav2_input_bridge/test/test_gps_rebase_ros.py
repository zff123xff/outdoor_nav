"""Isolated synthetic origin/odom test. No controller or hardware is launched."""
import os
import math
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
from sensor_msgs.msg import NavSatFix
from tf2_msgs.msg import TFMessage


# FCU origin messages may be fresh, latched from an earlier session, or
# completely unstamped. Exercise both FCU write acceptance and rejection.
# Dynamic odometry must still have a fresh timestamp.
@pytest.mark.parametrize('origin_stamp, accepts_write', [
    ('fresh', True), ('old', False), ('zero', True),
])
def test_gps_rebase(origin_stamp, accepts_write):
    executable = os.environ['INPUT_BRIDGE_EXECUTABLE']
    ns = 'gps_rebase_' + uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node('probe', namespace='/' + ns)
    ready, odoms, transforms, origin_requests = [], [], [], []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, 'navigation/gps_origin_ready', ready.append, latched)
    node.create_subscription(Odometry, 'odom', odoms.append, 10)
    node.create_subscription(TFMessage, '/' + ns + '/tf', transforms.append, 10)
    state = node.create_publisher(State, 'mavros/state', 10)
    origin = node.create_publisher(GeoPointStamped, 'mavros/gp_origin', latched)
    node.create_subscription(GeoPointStamped, 'mavros/set_gp_origin', origin_requests.append, 10)
    raw = node.create_publisher(Odometry, 'mavros/odom', 10)
    global_fix = node.create_publisher(NavSatFix, 'mavros/global_position/global', 10)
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

    def send_origin(changed=False, small=False):
        msg = GeoPointStamped()
        if origin_stamp == 'fresh':
            msg.header.stamp = node.get_clock().now().to_msg()
        elif origin_stamp == 'old':
            msg.header.stamp.sec = 1
        # Leave the default zero header stamp in the zero case.
        if accepts_write:
            lat, lon, alt = 30.8135548, 120.8344549, 9.0
        else:
            lat, lon, alt = 30.7939518, 120.8104288, 9.66429405266946
        msg.position.latitude = lat + (0.00003 if small else 0.001 if changed else 0)
        msg.position.longitude = lon
        msg.position.altitude = alt
        origin.publish(msg)

    def send_raw(stale=False, jump=False, rebased=False, small=False):
        msg = Odometry()
        msg.header.stamp = node.get_clock().now().to_msg()
        if stale:
            msg.header.stamp.sec -= 10
        msg.header.frame_id = ns + '/odom'
        msg.child_frame_id = ns + '/base_link'
        if accepts_write:
            x, y, z = 0.25, -0.5, -0.1
        else:
            x, y, z = 2297.391357421875, 2182.172119140625, -0.72
        msg.pose.pose.position.x = x + (10.0 if jump else 0.0)
        msg.pose.pose.position.y = y - (3.339584724 if small else 111.319490793 if rebased else 0.0)
        msg.pose.pose.position.z = z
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
        assert not origin_requests  # no FCU write before the connected heartbeat
        assert wait(lambda: bool(origin_requests),
                    publish=lambda: state.publish(State(connected=True)))
        request = origin_requests[0].position
        assert abs(request.latitude - 30.8135548) < 1e-9
        assert abs(request.longitude - 120.8344549) < 1e-9
        assert abs(request.altitude - 9.0) < 1e-9
        assert not wait(lambda: bool(odoms), 0.3, send_raw)
        # A rejected write has a bounded confirmation wait before rebasing
        # from the reported actual FCU origin.
        assert wait(lambda: ready and ready[-1].data and odoms and transforms,
                    seconds=12, publish=sample)
        expected = (0.25, -0.5, -0.1) if accepts_write else (0.364191, -0.270546, -0.055706)
        p = odoms[-1].pose.pose.position
        assert abs(p.x - expected[0]) < 0.001
        assert abs(p.y - expected[1]) < 0.001
        assert abs(p.z - expected[2]) < 0.001
        assert odoms[-1].twist.twist.linear.x == 0.25
        t = transforms[-1].transforms[0]
        assert abs(t.transform.translation.x - p.x) < 1e-6
        assert abs(t.transform.translation.z - p.z) < 1e-6
        assert node.count_publishers('mavros/set_gp_origin') == 1
        assert node.count_publishers('mavros/global_position/set_gp_origin') == 0
        # Drain any queued valid samples, then ensure stale dynamic odometry
        # is still rejected even after accepting an old or zero-stamped origin.
        wait(lambda: False, 0.2)
        count = len(odoms)
        assert not wait(lambda: len(odoms) > count, 0.3, lambda: send_raw(stale=True))
        # A report-only change must not rebase the odometry. Continue publishing.
        count = len(odoms)
        def changed_sample():
            state.publish(State(connected=True))
            send_origin(True)
            send_raw()
        wait(lambda: False, 0.5, changed_sample)
        assert len(odoms) > count and ready[-1].data
        p = odoms[-1].pose.pose.position
        assert abs(p.x - expected[0]) < 0.001
        assert abs(p.y - expected[1]) < 0.001
        assert abs(p.z - expected[2]) < 0.001
        assert len(origin_requests) == 1  # no repeated write during navigation
        # Origin first, then the local position switches to the new reference.
        count = len(odoms)
        def switched_sample():
            state.publish(State(connected=True))
            send_origin(True)
            send_raw(rebased=True)
        wait(lambda: False, 0.5, switched_sample)
        assert len(odoms) > count and ready[-1].data
        p = odoms[-1].pose.pose.position
        assert abs(p.x - expected[0]) < 0.01
        assert abs(p.y - expected[1]) < 0.01
        assert abs(p.z - expected[2]) < 0.001

        # Local position first, then the matching origin report. The bridge
        # pauses invalid output while the poller catches up, then recovers.
        def raw_first():
            state.publish(State(connected=True))
            send_raw()
        assert wait(lambda: ready and not ready[-1].data, publish=raw_first)
        wait(lambda: False, 0.2, raw_first)
        count = len(odoms)
        assert wait(lambda: ready[-1].data and len(odoms) > count, publish=sample)
        p = odoms[-1].pose.pose.position
        assert abs(p.x - expected[0]) < 0.001
        assert abs(p.y - expected[1]) < 0.001
        assert abs(p.z - expected[2]) < 0.001
        assert len(origin_requests) == 1

        # A sub-threshold shift can have already been published before the
        # poller notices it. Fresh accurate global fixes can corroborate the
        # new origin (without using their altitude or replacing raw odom).
        def small_raw_first():
            state.publish(State(connected=True))
            send_raw(small=True)
        wait(lambda: False, 0.3, small_raw_first)
        assert abs(odoms[-1].pose.pose.position.y - expected[1]) > 3.0

        def late_report():
            state.publish(State(connected=True))
            send_origin(small=True)
            send_raw(small=True)
            fix = NavSatFix()
            fix.header.stamp = node.get_clock().now().to_msg()
            fix.status.status = 0
            fix.latitude = 30.8135548 + math.degrees(expected[1] / 6378137.0)
            fix.longitude = 120.8344549 + math.degrees(
                expected[0] / (6378137.0 * math.cos(math.radians(30.8135548))))
            fix.altitude = 99.0  # Different vertical datum must not affect odom.
            fix.position_covariance = [0.01, 0., 0., 0., 0.01, 0., 0., 0., 1.]
            fix.position_covariance_type = 2
            global_fix.publish(fix)
        assert wait(lambda: ready[-1].data and
                    abs(odoms[-1].pose.pose.position.y - expected[1]) < 0.01,
                    publish=late_report)
        assert abs(odoms[-1].pose.pose.position.z - expected[2]) < 0.001
        # Return to original reference before unrelated jump test.
        wait(lambda: False, 0.3, sample)
        assert abs(odoms[-1].pose.pose.position.y - expected[1]) < 0.01
        assert len(origin_requests) == 1

        # A real unrelated jump must still fault after the readback window.
        def jump_sample():
            state.publish(State(connected=True))
            send_origin()
            send_raw(jump=True)
        assert wait(lambda: ready and not ready[-1].data, publish=jump_sample)
        wait(lambda: False, 3.2, jump_sample)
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
