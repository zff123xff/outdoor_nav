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
import json
import math
import queue
import threading
import time
from collections import Counter

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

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
        self.declare_parameter('event_queue_capacity', 20000)
        self.declare_parameter('flush_interval_s', 1.0)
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
        self.event_queue_capacity = int(self.get_parameter('event_queue_capacity').value)
        if self.event_queue_capacity <= 0:
            raise RuntimeError('event_queue_capacity must be positive')
        self.flush_interval_s = float(self.get_parameter('flush_interval_s').value)
        if self.flush_interval_s <= 0.0:
            raise RuntimeError('flush_interval_s must be positive')
        self.sport_timeout_s = float(self.get_parameter('sport_timeout_s').value)
        self.debug_suppress_sport_s = float(
            self.get_parameter('debug_suppress_sport_s').value)

        self._last_sport_at = None
        self._last_debug_at = None
        self._last_yaw_speed = None
        self._warned_topics = set()
        self._queue = queue.Queue(maxsize=self.event_queue_capacity)
        self._drop_counts = Counter()
        self._drop_lock = threading.Lock()
        self._writer_stop = object()
        self._last_flush_monotonic = time.monotonic()

        os.makedirs(self.output_dir, exist_ok=True)
        max_bytes = self.csv_max_mb * 1024 * 1024
        self.writers = {
            name: RotatingCsvWriter(
                os.path.join(self.output_dir, name + '.csv'), header,
                max_bytes=max_bytes, flush_each_row=self.flush_each_row)
            for name, header in CSV_HEADERS.items()
        }
        self._jsonl_files = {}
        self._writer_thread = threading.Thread(
            target=self._writer_loop, name='slam-debug-writer', daemon=True)
        self._writer_thread.start()
        self._map_sequences = Counter()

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

        self.create_subscription(Odometry, self._resolve('odom'),
                                 lambda msg: self._on_motion_odom(msg, 'nav2_input_bridge'), 20)
        for topic_name in ('cmd_vel', 'cmd_vel_nav', 'cmd_vel_nav_raw', 'cmd_vel_nav_safe'):
            topic = self._resolve(topic_name)
            self.create_subscription(
                Twist, topic,
                lambda msg, actual_topic=topic: self._on_twist(msg, actual_topic), 10)

        event_topics = {
            'fast_lio': self._resolve('lio_frame_diagnostics'),
            'backend': self._resolve('slam/backend_diagnostics'),
            'tf_occupancy': self._resolve('slam/occupancy_grid_ray_diagnostics'),
            'map_editor': self._resolve('slam/map_editor_diagnostics'),
            'stage': self._resolve('slam_debug/stage'),
        }
        for category, topic in event_topics.items():
            self.create_subscription(
                String, topic,
                lambda msg, kind=category, source=topic:
                    self._on_json_event(kind, source, msg), 50)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic_name in ('slam/occupancy_grid', 'map'):
            topic = self._resolve(topic_name)
            self.create_subscription(
                OccupancyGrid, topic,
                lambda msg, source=topic: self._on_map(source, msg), map_qos)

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
        self._enqueue(('csv', name, list(values)))

    def _enqueue(self, item):
        try:
            self._queue.put_nowait(item)
        except queue.Full:
            with self._drop_lock:
                self._drop_counts[item[1]] += 1

    @staticmethod
    def _json_safe(value):
        if isinstance(value, float):
            return value if math.isfinite(value) else None
        if isinstance(value, dict):
            return {key: SlamDebugRecorder._json_safe(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [SlamDebugRecorder._json_safe(item) for item in value]
        return value

    def _flush_outputs(self):
        for writer in self.writers.values():
            writer.flush()
        for stream in self._jsonl_files.values():
            stream.flush()

    def _writer_loop(self):
        while True:
            try:
                item = self._queue.get(timeout=self.flush_interval_s)
            except queue.Empty:
                try:
                    self._flush_outputs()
                except Exception as exc:
                    with self._drop_lock:
                        self._drop_counts['writer_error'] += 1
                    print('diagnostic flush error: %s' % exc, flush=True)
                continue
            try:
                if item is self._writer_stop:
                    return
                kind, name, value = item
                if kind == 'csv':
                    self.writers[name].write(value)
                else:
                    stream = self._jsonl_files.get(name)
                    if stream is None:
                        stream = open(os.path.join(self.output_dir, name + '.jsonl'),
                                      'a', encoding='utf-8', buffering=1024 * 1024)
                        self._jsonl_files[name] = stream
                    stream.write(json.dumps(self._json_safe(value), ensure_ascii=False, allow_nan=False,
                                            separators=(',', ':')) + '\n')
                if time.monotonic() - self._last_flush_monotonic >= self.flush_interval_s:
                    self._flush_outputs()
                    self._last_flush_monotonic = time.monotonic()
            except Exception as exc:
                with self._drop_lock:
                    self._drop_counts['writer_error'] += 1
                print('diagnostic writer error: %s' % exc, flush=True)
            finally:
                self._queue.task_done()

    def _on_json_event(self, category, topic, msg):
        try:
            try:
                event = json.loads(msg.data)
                if not isinstance(event, dict):
                    event = {'payload': event}
            except (TypeError, ValueError):
                event = {'payload': msg.data}
            event.update({
                'diagnostic_topic': topic,
                'recorder_ros_receive_ns': int(self.get_clock().now().nanoseconds),
                'recorder_monotonic_receive_ns': time.monotonic_ns(),
            })
            self._enqueue(('jsonl', category + '_diagnostics', event))
        except Exception as exc:
            with self._drop_lock:
                self._drop_counts['event_callback_error'] += 1
            self.get_logger().warning('could not capture %s diagnostic: %s' % (category, exc))

    def _on_map(self, topic, msg):
        try:
            self._map_sequences[topic] += 1
            self._enqueue(('jsonl', 'map_messages', {
                'event': 'occupancy_grid_received', 'topic': topic,
                'message_stamp_ns': int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec),
                'frame_id': msg.header.frame_id,
                'receive_ros_ns': int(self.get_clock().now().nanoseconds),
                'receive_monotonic_ns': time.monotonic_ns(),
                'local_receive_sequence': self._map_sequences[topic],
                'resolution_m': float(msg.info.resolution),
                'width_cells': int(msg.info.width), 'height_cells': int(msg.info.height),
                'origin_x_m': float(msg.info.origin.position.x),
                'origin_y_m': float(msg.info.origin.position.y),
                'origin_qx': float(msg.info.origin.orientation.x),
                'origin_qy': float(msg.info.origin.orientation.y),
                'origin_qz': float(msg.info.origin.orientation.z),
                'origin_qw': float(msg.info.origin.orientation.w),
                'cell_count': len(msg.data),
                'replacement_semantics': 'complete_occupancy_grid_message',
                'layer_action': 'replace_live_map_image',
                'origin_orientation_applied_by_map_editor': True,
            }))
        except Exception as exc:
            with self._drop_lock:
                self._drop_counts['map_callback_error'] += 1
            self.get_logger().warning('could not capture occupancy grid metadata: %s' % exc)

    def _on_twist(self, msg, topic):
        self._enqueue(('jsonl', 'motion', {
            'event': 'velocity_command', 'topic': topic,
            'receive_ros_ns': int(self.get_clock().now().nanoseconds),
            'receive_monotonic_ns': time.monotonic_ns(),
            'linear_x_mps': float(msg.linear.x), 'linear_y_mps': float(msg.linear.y),
            'linear_z_mps': float(msg.linear.z), 'angular_x_radps': float(msg.angular.x),
            'angular_y_radps': float(msg.angular.y), 'angular_z_radps': float(msg.angular.z),
        }))

    def _on_motion_odom(self, msg, source):
        pose = msg.pose.pose
        twist = msg.twist.twist
        self._enqueue(('jsonl', 'motion', {
            'event': 'odometry_velocity', 'source': source,
            'message_stamp_ns': int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec),
            'receive_ros_ns': int(self.get_clock().now().nanoseconds),
            'receive_monotonic_ns': time.monotonic_ns(),
            'frame_id': msg.header.frame_id, 'child_frame_id': msg.child_frame_id,
            'position_m': [float(pose.position.x), float(pose.position.y), float(pose.position.z)],
            'orientation_xyzw': [float(pose.orientation.x), float(pose.orientation.y),
                                 float(pose.orientation.z), float(pose.orientation.w)],
            'linear_velocity_mps': [float(twist.linear.x), float(twist.linear.y), float(twist.linear.z)],
            'angular_velocity_radps': [float(twist.angular.x), float(twist.angular.y),
                                       float(twist.angular.z)],
        }))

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
            self._on_motion_odom(msg, 'fast_lio')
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
        self._queue.join()
        self._queue.put(self._writer_stop)
        self._writer_thread.join()
        for stream in self._jsonl_files.values():
            stream.flush()
            stream.close()
        for name, writer in self.writers.items():
            writer.close()
            print('%s.csv: %d rows in %d file(s)' %
                  (name, writer.rows, len(writer.files)), flush=True)
        with self._drop_lock:
            dropped = dict(self._drop_counts)
        with open(os.path.join(self.output_dir, 'writer_status.json'), 'w', encoding='utf-8') as stream:
            json.dump({'dropped_events_by_stream': dropped,
                       'queue_capacity': self.event_queue_capacity}, stream, indent=2)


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
