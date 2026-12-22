#!/usr/bin/env python3
"""Test native GPS rate and read-only origin polling against fake FCU services."""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong, MessageInterval
from geographic_msgs.msg import GeoPointStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import NavSatFix
from robot_launch.mavros_global_rate import MavrosGlobalRate


def main():
    rclpy.init(args=['--ros-args', '-r', '__ns:=/rate_fixture'])
    fixture, rate = Node('fixture'), MavrosGlobalRate()
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    executor.add_node(rate)
    calls = []
    origin_calls = []
    connected = [True]
    origin_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    origin_pub = fixture.create_publisher(GeoPointStamped, 'mavros/gp_origin', origin_qos)
    def request_origin(request, response):
        origin_calls.append((request.command, request.param1, request.broadcast))
        origin = GeoPointStamped()
        origin.header.stamp = fixture.get_clock().now().to_msg()
        origin.position.latitude = 31.
        origin.position.longitude = 120.
        origin.position.altitude = 9.
        origin_pub.publish(origin)
        response.success = True
        response.result = 0
        return response
    fixture.create_service(CommandLong, 'mavros/cmd/command', request_origin)
    def interval(request, response):
        calls.append((request.message_id, request.message_rate))
        response.success = True
        return response
    fixture.create_service(MessageInterval, 'mavros/set_message_interval', interval)
    state = fixture.create_publisher(State, 'mavros/state', 10)
    fix = fixture.create_publisher(NavSatFix, 'mavros/global_position/global', 10)
    fixture.create_timer(.2, lambda: state.publish(State(connected=connected[0])))
    fixture.create_timer(1./30., lambda: fix.publish(NavSatFix(latitude=31., longitude=120.)))
    try:
        deadline = time.monotonic()+13.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if calls and rate.configured and len(rate.samples) >= 150 and len(origin_calls) >= 2:
                break
        assert calls == [(33, 30.)], calls
        assert rate.configured and len(rate.samples) >= 150
        hz = (len(rate.samples)-1)/(rate.samples[-1]-rate.samples[0])
        assert 27. <= hz <= 33., hz
        assert len(origin_calls) >= 2 and all(call == (512, 49., False) for call in origin_calls), origin_calls
        # Disconnect must suppress polling; reconnect must request immediately
        # without waiting for the previous five-second interval.
        connected[0] = False
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert not rate.connected
        before = len(origin_calls)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert len(origin_calls) == before
        connected[0] = True
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline and len(origin_calls) == before:
            executor.spin_once(timeout_sec=.02)
        assert len(origin_calls) > before
        assert all(call == (512, 49., False) for call in origin_calls), origin_calls
        print(f'PASS: GLOBAL_POSITION_INT id=33, request=30 Hz; actual fixture reception={hz:.1f} Hz')
    finally:
        for node in (rate, fixture):
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
