"""Request native GLOBAL_POSITION_INT at 30 Hz and read the FCU EKF origin."""
from collections import deque
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong, MessageInterval
from sensor_msgs.msg import NavSatFix


class MavrosGlobalRate(Node):
    def __init__(self):
        super().__init__('mavros_global_rate')
        self.connected = False
        self.configured = False
        self.pending = None
        self.pending_since = 0.
        self.last_request = 0.
        self.samples = deque(maxlen=300)
        self.last_state_rx = None
        self.origin_pending = None
        self.origin_pending_since = 0.
        self.last_origin_request = None
        self.origin_ack = None
        self.origin_clients = [self.create_client(CommandLong, name) for name in
                               ('mavros/cmd/command', 'mavros/command')]
        self.interval_clients = [self.create_client(MessageInterval, name) for name in
                        ('mavros/set_message_interval', 'mavros/sys/set_message_interval')]
        self.create_subscription(State, 'mavros/state', self.state, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, 'mavros/global_position/global', self.fix, qos_profile_sensor_data)
        self.create_timer(5., self.tick)
        # Independent of the rate-verification early return. Poll even after
        # GPS 30 Hz is confirmed: navigation can subscribe long after boot.
        # Timer jitter must not accidentally skip every other 1 Hz tick.
        self.create_timer(1., self.poll_origin)

    def state(self, msg):
        now = time.monotonic()
        gap = self.last_state_rx is None or now - self.last_state_rx > 3.
        changed = msg.connected != self.connected
        if changed:
            self.configured = False
            self.samples.clear()
        if changed or gap:
            self.reset_origin_request()
        self.connected = msg.connected
        self.last_state_rx = now
        if self.connected and (changed or gap):
            self.poll_origin()

    def reset_origin_request(self):
        pending, self.origin_pending = self.origin_pending, None
        if pending is not None:
            pending.cancel()
        self.last_origin_request = None
        self.origin_ack = None

    def poll_origin(self):
        now = time.monotonic()
        if not self.connected or self.last_state_rx is None or now - self.last_state_rx > 3.:
            self.reset_origin_request()
            return
        if self.origin_pending is not None:
            if now - self.origin_pending_since < 8.:
                return
            pending, self.origin_pending = self.origin_pending, None
            pending.cancel()
            self.get_logger().warning('GPS_GLOBAL_ORIGIN request timed out',
                                      throttle_duration_sec=15.)
        if self.last_origin_request is not None and now - self.last_origin_request < 0.95:
            return
        client = next((c for c in self.origin_clients if c.service_is_ready()), None)
        if client is None:
            self.get_logger().warning('Waiting for MAVROS CommandLong service to read EKF origin',
                                      throttle_duration_sec=15.)
            return

        self.last_origin_request = now
        self.origin_pending_since = now
        # MAV_CMD_REQUEST_MESSAGE (512), GPS_GLOBAL_ORIGIN (49). Read only:
        # never emit SET_GPS_GLOBAL_ORIGIN or modify the FCU reference.
        request = CommandLong.Request(broadcast=False, command=512,
                                      confirmation=0, param1=49.)
        try:
            future = client.call_async(request)
        except Exception as error:
            self.get_logger().warning(f'GPS_GLOBAL_ORIGIN request failed: {error}',
                                      throttle_duration_sec=15.)
            return
        self.origin_pending = future

        def done(result):
            if self.origin_pending is not result:
                return
            self.origin_pending = None
            try:
                ack = result.result()
                status = (bool(ack.success), int(ack.result))
            except Exception:
                status = (False, None)
            if status != self.origin_ack:
                self.origin_ack = status
                if status[0]:
                    self.get_logger().info('GPS_GLOBAL_ORIGIN read request acknowledged; '
                                           'waiting for actual gp_origin message')
                else:
                    self.get_logger().warning(f'GPS_GLOBAL_ORIGIN read request rejected: result={status[1]}')
        future.add_done_callback(done)

    def fix(self, msg):
        self.samples.append(time.monotonic())

    def tick(self):
        now = time.monotonic()
        hz = ((len(self.samples)-1)/(self.samples[-1]-self.samples[0])
              if len(self.samples) > 1 and now-self.samples[-1] < 1. else 0.)
        if self.configured and 27. <= hz <= 33.:
            self.get_logger().info(f'GPS global NavSatFix verified: {hz:.1f} Hz')
            return
        if self.pending:
            if now-self.pending_since < 8.:
                return
            self.pending.cancel()
            self.pending = None
        if not self.connected:
            self.get_logger().warning('Waiting for MAVROS FCU connection; GPS 30 Hz not verified')
            return
        if now-self.last_request < 10.:
            return
        client = next((c for c in self.interval_clients if c.service_is_ready()), None)
        if client is None:
            self.get_logger().warning('Waiting for MAVROS set_message_interval service')
            return
        self.last_request = now
        self.pending_since = now
        future = client.call_async(MessageInterval.Request(message_id=33, message_rate=30.))
        self.pending = future
        def done(result):
            if self.pending is not result:
                return
            self.pending = None
            try:
                self.configured = bool(result.result().success)
            except Exception:
                self.configured = False
            self.get_logger().info(f'GLOBAL_POSITION_INT 30 Hz request accepted={self.configured}; measured={hz:.1f} Hz')
            if not self.configured or hz < 27.:
                self.get_logger().warning('GPS rate not yet verified; check FCU stream support, EKF and serial bandwidth')
        future.add_done_callback(done)


def main(args=None):
    rclpy.init(args=args)
    node = MavrosGlobalRate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
