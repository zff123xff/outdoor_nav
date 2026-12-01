"""slam_debug_recorder: write the Task 8 CSV set from live ROS topics.

The node intentionally owns all CSV I/O. FAST-LIO only publishes topics; it
must never be blocked by file writes on its main thread.

Topics (relative names are resolved inside ``namespace``):
  * ``lio_degeneracy``  -> degeneracy.csv
  * ``lio_debug_info``  -> gating.csv, zupt.csv (and the query columns of
                           time_sync.csv once Task 4 publishes it)
  * ``Odometry``        -> odom.csv
  * ``sport_topic``     -> time_sync.csv (absolute, default /lf/sportmodestate)

Every CSV is created with its header at startup, even when the source topic
does not exist yet. Missing optional data is written as an empty cell, never
invented.
"""

from __future__ import annotations

import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from slam_debug_recorder.csv_io import RotatingCsvWriter
from slam_debug_recorder.fields import (
    CSV_HEADERS, at, gating_source, norm3, stamp_seconds,
)

try:  # fast_lio is required for the real system; keep the recorder usable
    from fast_lio.msg import LioDegeneracy  # noqa: F401
except Exception:  # pragma: no cover - exercised only on partial installs
    LioDegeneracy = None

try:
    from fast_lio.msg import LioDebugInfo
except Exception:  # pragma: no cover
    LioDebugInfo = None

try:
    from unitree_go.msg import SportModeState
except Exception:  # pragma: no cover - unitree_go is not installed everywhere
    SportModeState = None


class SlamDebugRecorder(Node):

    def __init__(self):
        super().__init__('slam_debug_recorder')

        self.declare_parameter('output_dir', '')
        self.declare_parameter('namespace', 'robot_1')
        self.declare_parameter('degeneracy_topic', 'lio_degeneracy')
        self.declare_parameter('odom_topic', 'Odometry')
        self.declare_parameter('debug_topic', 'lio_debug_info')
        self.declare_parameter('sport_topic', '/lf/sportmodestate')
        self.declare_parameter('csv_max_mb', 200)
        self.declare_parameter('flush_each_row', True)
        self.declare_parameter('sport_timeout_s', 0.3)
        # While /lio_debug_info is fresh it already carries the SportModeState
        # timing, so raw sport rows are suppressed to avoid duplicate rows.
        self.declare_parameter('debug_suppress_sport_s', 2.0)

        self.output_dir = os.path.abspath(os.path.expanduser(
            str(self.get_parameter('output_dir').value)))
        if not str(self.get_parameter('output_dir').value).strip():
            raise RuntimeError(
                'output_dir is required; pass -p output_dir:=/path/to/csv')
        self.namespace = str(self.get_parameter('namespace').value).strip('/')
        self.csv_max_mb = int(self.get_parameter('csv_max_mb').value)
        if self.csv_max_mb <= 0:
            raise RuntimeError('csv_max_mb must be positive')
        self.flush_each_row = bool(self.get_parameter('flush_each_row').value)
        self.sport_timeout_s = float(self.get_parameter('sport_timeout_s').value)
        self.debug_suppress_sport_s = float(
            self.get_parameter('debug_suppress_sport_s').value)

        self._last_sport_at = None
        self._last_debug_at = None
        self._last_yaw_speed = None
        self._warned_topics = set()

        os.makedirs(self.output_dir, exist_ok=True)
        max_bytes = self.csv_max_mb * 1024 * 1024
        self.writers = {
            name: RotatingCsvWriter(
                os.path.join(self.output_dir, name + '.csv'), header,
                max_bytes=max_bytes, flush_each_row=self.flush_each_row)
            for name, header in CSV_HEADERS.items()
        }

        self._subscribe()
        self._timeout_timer = self.create_timer(1.0, self._on_timeout_tick)

        self.get_logger().info(
            'recording CSV to %s (namespace=%r, csv_max_mb=%d)' %
            (self.output_dir, self.namespace, self.csv_max_mb))

    # ------------------------------------------------------------------ topics
    def _resolve(self, topic):
        topic = str(topic).strip()
        if not topic:
            return ''
        if topic.startswith('/'):
            return topic
        if self.namespace:
            return '/' + self.namespace + '/' + topic
        return '/' + topic

    def _subscribe(self):
        degeneracy_topic = self._resolve(
            self.get_parameter('degeneracy_topic').value)
        odom_topic = self._resolve(self.get_parameter('odom_topic').value)
        debug_topic = self._resolve(self.get_parameter('debug_topic').value)
        sport_topic = str(self.get_parameter('sport_topic').value).strip()

        if LioDegeneracy is not None:
            self.create_subscription(
                LioDegeneracy, degeneracy_topic, self._on_degeneracy, 20)
            self.get_logger().info('subscribed %s (LioDegeneracy)' % degeneracy_topic)
        else:
            self.get_logger().error(
                'fast_lio messages are unavailable; degeneracy.csv will stay empty')

        self.create_subscription(Odometry, odom_topic, self._on_odometry, 20)
        self.get_logger().info('subscribed %s (Odometry)' % odom_topic)

        if LioDebugInfo is not None:
            self.create_subscription(
                LioDebugInfo, debug_topic, self._on_debug_info, 20)
            self.get_logger().info('subscribed %s (LioDebugInfo)' % debug_topic)
        else:
            self.get_logger().warning(
                'LioDebugInfo is unavailable; gating.csv/zupt.csv will stay empty '
                'until fast_lio is rebuilt')

        if SportModeState is not None:
            self.create_subscription(
                SportModeState, sport_topic, self._on_sport_state, 50)
            self.get_logger().info('subscribed %s (SportModeState)' % sport_topic)
        else:
            self.get_logger().warning(
                'unitree_go is unavailable; time_sync.csv will only contain '
                'timeout rows (sport_header_stamp empty)')

    # ------------------------------------------------------------------ writers
    def _write(self, name, values):
        try:
            self.writers[name].write(values)
        except Exception as exc:  # keep the recorder alive on one bad row
            self.get_logger().error('failed writing %s row: %s' % (name, exc))

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --------------------------------------------------------------- callbacks
    def _on_degeneracy(self, msg):
        try:
            lam = msg.lambda_normalized
            weak = msg.weak_dir_body
            self._write('degeneracy', [
                stamp_seconds(msg.header.stamp),
                bool(msg.valid),
                int(msg.effective_points),
                float(msg.residual_mean),
                at(lam, 0), at(lam, 1), at(lam, 2),
                float(msg.lambda_ratio),
                at(weak, 0), at(weak, 1), at(weak, 2),
                bool(msg.ground_dominant),
                int(msg.level),
                float(msg.confidence),
            ])
        except Exception as exc:
            self.get_logger().error('bad lio_degeneracy message: %s' % exc)

    def _on_odometry(self, msg):
        try:
            pose = msg.pose.pose
            vel = msg.twist.twist.linear
            cov = msg.twist.covariance
            self._write('odom', [
                stamp_seconds(msg.header.stamp),
                pose.position.x, pose.position.y, pose.position.z,
                vel.x, vel.y, vel.z,
                at(cov, 0), at(cov, 7), at(cov, 14),
            ])
        except Exception as exc:
            self.get_logger().error('bad Odometry message: %s' % exc)

    def _on_sport_state(self, msg):
        try:
            received = self._now_s()
            self._last_sport_at = received
            self._last_yaw_speed = float(getattr(msg, 'yaw_speed', 0.0))
            header = stamp_seconds(getattr(msg, 'stamp', None))
            if self._debug_is_fresh(received):
                return
            delta = None
            if header is not None:
                delta = header - received
            self._write('time_sync', [
                received, header, received, delta,
                None, None, False, None,
            ])
        except Exception as exc:
            self.get_logger().error('bad SportModeState message: %s' % exc)

    def _on_debug_info(self, msg):
        try:
            received = self._now_s()
            self._last_debug_at = received
            stamp = stamp_seconds(msg.header.stamp)
            p_vel = msg.p_vel
            sport_vel = msg.sport_vel_b
            lio_vel = msg.lio_vel_b
            cov = msg.cov_used

            self._write('gating', [
                stamp,
                at(p_vel, 0), at(p_vel, 1), at(p_vel, 2),
                at(sport_vel, 0), at(sport_vel, 1), at(sport_vel, 2),
                at(lio_vel, 0), at(lio_vel, 1), at(lio_vel, 2),
                float(msg.innov_norm), int(msg.gate_result),
                at(cov, 0), at(cov, 4), at(cov, 8),
                gating_source(msg.gate_result, msg.skip_reason),
                at(msg.w_lidar, 0), at(msg.w_lidar, 1), at(msg.w_lidar, 2),
                at(msg.w_sport, 0), at(msg.w_sport, 1), at(msg.w_sport, 2),
                float(msg.c_pvel),
            ])

            self._write('zupt', [
                stamp, bool(msg.zupt_active), norm3(lio_vel),
                self._last_yaw_speed, None,
            ])

            sport_header = float(msg.sport_header_stamp)
            sport_received = float(msg.sport_received_stamp)
            delta = None
            if sport_received > 0.0:
                delta = sport_header - sport_received
            self._write('time_sync', [
                stamp,
                sport_header if sport_header > 0.0 else None,
                sport_received if sport_received > 0.0 else None,
                delta,
                stamp,
                float(msg.query_diff),
                bool(msg.sport_timeout),
                None,
            ])
        except Exception as exc:
            self.get_logger().error('bad lio_debug_info message: %s' % exc)

    def _debug_is_fresh(self, now):
        return (self._last_debug_at is not None and
                now - self._last_debug_at <= self.debug_suppress_sport_s)

    def _on_timeout_tick(self):
        """Record SportModeState timeouts once per second while it is stale."""
        try:
            now = self._now_s()
            if self._debug_is_fresh(now):
                return
            if (self._last_sport_at is not None and
                    now - self._last_sport_at <= self.sport_timeout_s):
                return
            self._write('time_sync', [now, None, None, None, None, None, True, None])
        except Exception as exc:
            self.get_logger().error('timeout tick failed: %s' % exc)

    # ----------------------------------------------------------------- shutdown
    def close(self):
        # Use stdout rather than the ROS logger: a SIGINT shutdown may have
        # invalidated the ROS context already, and this summary must survive
        # in log/recorder.log.
        for name, writer in self.writers.items():
            writer.close()
            print('%s.csv: %d rows in %d file(s)' %
                  (name, writer.rows, len(writer.files)), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SlamDebugRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
