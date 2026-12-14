#!/usr/bin/env python3
"""Offline analysis for a mapping_diagnostics.sh capture session."""

import argparse
import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path


def read_jsonl_files(directory):
    events = []
    for path in sorted(Path(directory).glob("*.jsonl")):
        with path.open(encoding="utf-8", errors="replace") as stream:
            for line_number, line in enumerate(stream, 1):
                try:
                    event = json.loads(line)
                except (ValueError, TypeError):
                    events.append({"event": "malformed_jsonl", "source_file": path.name,
                                   "line": line_number, "raw": line[:500]})
                    continue
                if isinstance(event, dict):
                    event["_source_file"] = path.name
                    events.append(event)
    return events


def as_int(value):
    try:
        return None if value is None else int(value)
    except (TypeError, ValueError, OverflowError):
        return None


def finite(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (TypeError, ValueError, OverflowError):
        return None


def stamp_of(event):
    for key in ("scan_end_sensor_ns", "cloud_stamp_ns", "sensor_stamp_ns",
                "stamp_ns", "message_stamp_ns", "map_stamp_ns"):
        stamp = as_int(event.get(key))
        if stamp is not None and stamp > 0:
            return stamp
    return None


def monotonic_of(event):
    for key in ("monotonic_start_ns", "message_receive_monotonic_ns",
                "publish_monotonic_ns", "recorder_monotonic_receive_ns",
                "receive_monotonic_ns", "operator_monotonic_time_ns"):
        value = as_int(event.get(key))
        if value is not None and value > 0:
            return value
    return None


def percentile(values, pct):
    values = sorted(value for value in values if value is not None and math.isfinite(value))
    if not values:
        return None
    if len(values) == 1:
        return values[0]
    index = (len(values) - 1) * pct / 100.0
    low = int(index)
    high = min(low + 1, len(values) - 1)
    return values[low] + (values[high] - values[low]) * (index - low)


def write_summary(path, summary):
    with path.open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def write_csv(path, rows, preferred=None):
    rows = list(rows)
    if not rows:
        return
    fields = list(preferred or [])
    for row in rows:
        for key in row:
            if key not in fields:
                fields.append(key)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def stage_events(events):
    result = []
    allowed = {"stationary", "slow_straight", "fast_straight", "slow_rotate",
               "fast_rotate", "normal_gait", "stopped", "loop_closure", "save_map"}
    for event in events:
        if event.get("stage") not in allowed:
            continue
        when = monotonic_of(event)
        if when is not None:
            result.append((when, event["stage"], event))
    return sorted(result)


def stage_at(monotonic_ns, stages):
    if monotonic_ns is None or not stages:
        return "unmarked"
    times = [row[0] for row in stages]
    index = bisect.bisect_right(times, monotonic_ns) - 1
    return stages[index][1] if index >= 0 else "before_first_marker"


def nearest_by_stamp(events, stamp, tolerance_ns=50_000_000):
    candidates = [(abs(candidate - stamp), event) for event in events
                  if (candidate := stamp_of(event)) is not None]
    if not candidates:
        return None
    delta, event = min(candidates, key=lambda row: row[0])
    return event if delta <= tolerance_ns else None


def transform_matrix(translation, quaternion, np):
    x, y, z = [float(value) for value in translation]
    qx, qy, qz, qw = [float(value) for value in quaternion]
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        raise ValueError("zero quaternion")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ]
    matrix[:3, 3] = [x, y, z]
    return matrix


def pose_matrix(pose, np):
    if not isinstance(pose, list) or len(pose) != 7:
        raise ValueError("pose must be [x,y,z,qx,qy,qz,qw]")
    return transform_matrix(pose[:3], pose[3:], np)


def apply_transform(points, matrix, np):
    if points.size == 0:
        return points
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def chain_residual(event, np):
    map_odom = event.get("tf_map_from_odom")
    odom_base = event.get("tf_odom_from_base")
    map_base = event.get("tf_map_from_base")
    if not all(isinstance(item, dict) for item in (map_odom, odom_base, map_base)):
        return None
    try:
        first = transform_matrix(map_odom["translation_xyz"], map_odom["rotation_xyzw"], np)
        second = transform_matrix(odom_base["translation_xyz"], odom_base["rotation_xyzw"], np)
        actual = transform_matrix(map_base["translation_xyz"], map_base["rotation_xyzw"], np)
        delta = np.linalg.inv(actual) @ first @ second
        translation_error = float(np.linalg.norm(delta[:3, 3]))
        cosine = max(-1.0, min(1.0, (float(np.trace(delta[:3, :3])) - 1.0) * 0.5))
        return translation_error, math.acos(cosine)
    except (KeyError, TypeError, ValueError, np.linalg.LinAlgError):
        return None


def build_stamp_index(events):
    rows = sorted((stamp_of(event), event) for event in events
                  if stamp_of(event) is not None)
    return [row[0] for row in rows], [row[1] for row in rows]


def nearest_index(index, stamp, tolerance_ns=50_000_000):
    stamps, rows = index
    if stamp is None or not stamps:
        return None, None
    position = bisect.bisect_left(stamps, stamp)
    candidates = []
    if position < len(stamps):
        candidates.append(position)
    if position:
        candidates.append(position - 1)
    selected = min(candidates, key=lambda i: abs(stamps[i] - stamp))
    delta = stamps[selected] - stamp
    return (rows[selected], delta) if abs(delta) <= tolerance_ns else (None, None)


def correlation_rows(fast_events, occupancy_events, backend_events):
    occupancy_index = build_stamp_index(occupancy_events)
    backend_index = build_stamp_index(backend_events)
    rows = []
    for fast in fast_events:
        stamp = stamp_of(fast)
        if stamp is None:
            continue
        occupancy, occupancy_delta = nearest_index(occupancy_index, stamp)
        backend, backend_delta = nearest_index(backend_index, stamp)
        rows.append({
            "cloud_stamp_ns": stamp,
            "fast_lio_frame_seq": fast.get("frame_seq"),
            "fast_lio_outcome": fast.get("outcome"),
            "occupancy_stamp_ns": stamp_of(occupancy) if occupancy else None,
            "occupancy_delta_ns": occupancy_delta,
            "occupancy_result": occupancy.get("processing_result") if occupancy else None,
            "backend_stamp_ns": stamp_of(backend) if backend else None,
            "backend_delta_ns": backend_delta,
            "backend_keyframe_count": backend.get("keyframe_count") if backend else None,
            "point_time_span_ns": fast.get("point_time_span_ns"),
            "lidar_imu_runtime_offset_s": fast.get("lidar_imu_runtime_offset_s"),
            "imu_stream_covers_scan": fast.get("imu_stream_covers_scan"),
            "imu_samples_directly_cover_scan": fast.get("imu_samples_directly_cover_scan"),
            "fast_lio_processing_ms": fast.get("processing_duration_ms"),
            "occupancy_tf_wait_ms": occupancy.get("tf_wait_ms") if occupancy else None,
            "occupancy_grid_update_ms": occupancy.get("grid_update_duration_ms") if occupancy else None,
            "occupancy_input_points": occupancy.get("input_point_count") if occupancy else None,
            "occupancy_rays_applied": occupancy.get("points_with_rays_applied") if occupancy else None,
            "occupancy_hit_updates": occupancy.get("grid_hit_cell_update_operations") if occupancy else None,
            "occupancy_free_updates": occupancy.get("grid_free_cell_update_operations") if occupancy else None,
        })
    return rows


def metric_rows(events):
    metrics = {}
    def add(name, value, stamp, unit):
        value = finite(value)
        if value is None:
            return
        metrics.setdefault(name, {"unit": unit, "samples": []})["samples"].append(
            (value, stamp))

    for event in events:
        kind = event.get("event")
        stamp = stamp_of(event)
        if kind == "fast_lio_frame":
            span = event.get("point_time_span_ns")
            add("point_time_span", None if span is None else span / 1e6, stamp, "ms")
            offset = finite(event.get("lidar_imu_runtime_offset_s"))
            add("lidar_imu_runtime_offset_abs", None if offset is None else abs(offset) * 1e3,
                stamp, "ms")
            add("fast_lio_processing", event.get("processing_duration_ms"), stamp, "ms")
            add("point_to_plane_residual_p95",
                event.get("point_to_plane_residual_abs_p95_m"), stamp, "m")
        elif kind == "occupancy_grid_frame":
            delta = event.get("cloud_minus_nearest_odom_ns")
            add("cloud_odom_time_delta_abs",
                None if delta is None else abs(delta) / 1e6, stamp, "ms")
            add("tf_wait", event.get("tf_wait_ms"), stamp, "ms")
            add("queue_wait", event.get("queue_wait_ms"), stamp, "ms")
            add("grid_update", event.get("grid_update_duration_ms"), stamp, "ms")
            add("point_processing_and_publish", event.get("point_processing_and_publish_ms"), stamp, "ms")
            for tf_name in ("tf_map_from_cloud", "tf_map_from_lidar",
                            "tf_map_from_base", "tf_map_from_odom",
                            "tf_odom_from_base"):
                tf = event.get(tf_name)
                if not isinstance(tf, dict):
                    continue
                query = as_int(tf.get("query_stamp_ns"))
                returned = as_int(tf.get("returned_stamp_ns"))
                if query is not None and returned is not None:
                    add("tf_return_stamp_delta_abs",
                        abs(returned - query) / 1e6, stamp, "ms")
            try:
                import numpy as np
                chain = chain_residual(event, np)
            except ImportError:
                chain = None
            if chain:
                add("tf_chain_translation_residual", chain[0], stamp, "m")
                add("tf_chain_rotation_residual", chain[1], stamp, "rad")
        elif kind == "map_editor_map_received":
            add("map_editor_image_conversion", event.get("image_conversion_ms"), stamp, "ms")
        elif kind == "ndt_alignment":
            add("ndt_fitness", event.get("fitness"), stamp, "fitness")
            add("ndt_overlap_ratio_diagnostic_only",
                event.get("overlap_ratio_diagnostic_only"), stamp, "ratio")
            add("ndt_alignment_duration", event.get("elapsed_ms"), stamp, "ms")
            add("ndt_delta_translation", event.get("delta_translation_m"), stamp, "m")
            add("ndt_delta_rotation", event.get("delta_rotation_deg"), stamp, "deg")
        elif kind == "map_to_odom_correction":
            translation = event.get("translation_xyz")
            if isinstance(translation, list) and len(translation) == 3:
                values = [finite(value) for value in translation]
                if all(value is not None for value in values):
                    add("map_to_odom_translation_magnitude",
                        math.sqrt(sum(value * value for value in values)), stamp, "m")

    summary = {}
    for name, data in metrics.items():
        samples = data["samples"]
        values = [item[0] for item in samples]
        maximum = max(samples, key=lambda item: item[0])
        summary[name] = {
            "unit": data["unit"],
            "count": len(values),
            "p50": percentile(values, 50),
            "p95": percentile(values, 95),
            "p99": percentile(values, 99),
            "max": maximum[0],
            "max_stamp_ns": maximum[1],
        }
    return metrics, summary


def anomaly_rows(events, metrics):
    p99 = {name: percentile([item[0] for item in data["samples"]], 99)
           for name, data in metrics.items()}
    metric_fields = {
        "fast_lio_frame": {
            "fast_lio_processing": ("processing_duration_ms", 1.0),
            "point_time_span": ("point_time_span_ns", 1e-6),
            "lidar_imu_runtime_offset_abs": ("lidar_imu_runtime_offset_s", 1e3),
            "point_to_plane_residual_p95": ("point_to_plane_residual_abs_p95_m", 1.0),
        },
        "occupancy_grid_frame": {
            "tf_wait": ("tf_wait_ms", 1.0),
            "queue_wait": ("queue_wait_ms", 1.0),
            "grid_update": ("grid_update_duration_ms", 1.0),
            "point_processing_and_publish": ("point_processing_and_publish_ms", 1.0),
            "cloud_odom_time_delta_abs": ("cloud_minus_nearest_odom_ns", 1e-6),
        },
        "map_editor_map_received": {
            "map_editor_image_conversion": ("image_conversion_ms", 1.0),
        },
    }
    anomalies = []
    for event in events:
        kind = event.get("event")
        reasons = []
        if kind == "fast_lio_frame":
            if event.get("imu_stream_covers_scan") is False:
                reasons.append("imu_stream_does_not_cover_scan")
            if event.get("imu_samples_directly_cover_scan") is False:
                reasons.append("deskew_samples_do_not_directly_cover_scan")
        if kind == "occupancy_cloud_drop":
            reasons.append("occupancy_cloud_dropped:" + str(event.get("drop_reason")))
        if kind == "occupancy_grid_frame":
            if event.get("tf_time_rollback") is True:
                reasons.append("cloud_time_rollback")
            if event.get("processing_result") not in (None, "processed"):
                reasons.append("occupancy_processing_result:" + str(event.get("processing_result")))
        if kind == "ndt_alignment" and event.get("scope") == "save_loop_candidate":
            if event.get("accepted_by_existing_gates") is False:
                reasons.append("loop_candidate_rejected:" + str(event.get("rejection_reason")))
        for metric, (field, scale) in metric_fields.get(kind, {}).items():
            raw = finite(event.get(field))
            if raw is None:
                continue
            value = abs(raw) * scale if metric.endswith("_abs") or "delta_abs" in metric else raw * scale
            limit = p99.get(metric)
            if limit is not None and value > limit:
                reasons.append("%s_above_p99" % metric)
        if reasons:
            anomalies.append({
                "stamp_ns": stamp_of(event),
                "event": kind,
                "reasons": ";".join(sorted(set(reasons))),
                "source_file": event.get("_source_file"),
                "event_json": json.dumps(event, ensure_ascii=False, separators=(",", ":")),
            })
    return anomalies


def load_stage_markers(events, metadata_directory):
    markers = []
    for event in events:
        if not event.get("stage"):
            continue
        stamp = (as_int(event.get("recorder_ros_receive_ns")) or
                 as_int(event.get("receive_ros_ns")) or
                 as_int(event.get("operator_wall_time_ns")))
        if stamp is not None:
            markers.append((stamp, event.get("stage", "unmarked")))
    path = Path(metadata_directory) / "test_stages.jsonl"
    if path.exists():
        with path.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                try:
                    event = json.loads(line)
                except ValueError:
                    continue
                stamp = as_int(event.get("operator_wall_time_ns"))
                if stamp is not None:
                    markers.append((stamp, event.get("stage", "unmarked")))
    return sorted(set(markers))


def stage_for_stamp(stamp, markers):
    if stamp is None or not markers:
        return "unmarked"
    stamps = [item[0] for item in markers]
    position = bisect.bisect_right(stamps, stamp) - 1
    return markers[position][1] if position >= 0 else "before_first_marker"


def write_report(path, summary, event_counts, correlation_count, anomaly_count, notes):
    with path.open("w", encoding="utf-8") as stream:
        stream.write("# Mapping diagnostics analysis\n\n")
        stream.write("Percentile summary follows.\n\n")
        for name, row in sorted(summary.items()):
            stream.write("%s: n=%d p50=%s p95=%s p99=%s max=%s at %s ns\n" %
                         (name, row["count"], row["p50"], row["p95"],
                          row["p99"], row["max"], row["max_stamp_ns"]))
        stream.write("Correlated frames: %d; anomalies: %d\n" %
                     (correlation_count, anomaly_count))
        for note in notes:
            stream.write("- %s\n" % note)


def plot_scan_imu(events, output_path):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    rows = [event for event in events if event.get("event") == "fast_lio_frame"
            and as_int(event.get("scan_start_sensor_ns")) is not None]
    if not rows:
        return False
    rows.sort(key=lambda event: as_int(event["scan_start_sensor_ns"]))
    if len(rows) > 5000:
        stride = int(math.ceil(len(rows) / 5000))
        rows = rows[::stride]
    origin = as_int(rows[0]["scan_start_sensor_ns"])
    fig, axis = plt.subplots(figsize=(12, 5))
    for index, event in enumerate(rows):
        scan_start = as_int(event.get("scan_start_sensor_ns"))
        scan_end = as_int(event.get("scan_end_sensor_ns"))
        imu_start = as_int(event.get("imu_deskew_samples_start_sensor_ns"))
        imu_end = as_int(event.get("imu_deskew_samples_end_sensor_ns"))
        if scan_start is None or scan_end is None:
            continue
        axis.plot([(scan_start - origin) * 1e-9, (scan_end - origin) * 1e-9],
                  [index, index], color="tab:blue", linewidth=1)
        if imu_start is not None and imu_end is not None:
            axis.plot([(imu_start - origin) * 1e-9, (imu_end - origin) * 1e-9],
                      [index + 0.18, index + 0.18], color="tab:orange", linewidth=1)
        if event.get("imu_stream_covers_scan") is False:
            axis.scatter([(scan_start - origin) * 1e-9], [index], color="red", s=8)
    axis.set_xlabel("Sensor time relative to first scan (s)")
    axis.set_ylabel("FAST-LIO frame")
    axis.set_title("Blue: LiDAR scan; orange: IMU samples used; red: coverage warning")
    axis.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(output_path, dpi=140)
    plt.close(fig)
    return True


def plot_motion_and_correction(events, output_path):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    motion = [event for event in events if event.get("event") == "odometry_velocity"
              and isinstance(event.get("linear_velocity_mps"), list)]
    corrections = [event for event in events if event.get("event") == "map_to_odom_correction"
                   and isinstance(event.get("translation_xyz"), list)]
    if not motion or not corrections:
        return False
    motion.sort(key=lambda event: stamp_of(event) or 0)
    corrections.sort(key=lambda event: stamp_of(event) or 0)
    base = min((stamp_of(event) or 0) for event in motion)
    fig, (axis, correction_axis) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    for component, label, color in ((0, "odom linear vx", "tab:blue"),
                                    (1, "odom linear vy", "tab:cyan")):
        data = [(stamp_of(event), finite(event["linear_velocity_mps"][component]))
                for event in motion if len(event["linear_velocity_mps"]) > component]
        data = [(stamp, value) for stamp, value in data if stamp and value is not None]
        if data:
            axis.plot([(stamp - base) * 1e-9 for stamp, _ in data],
                      [value for _, value in data], label=label, color=color, alpha=0.8)
    axis.set_ylabel("Velocity (m/s)")
    angular_data = [
        (stamp_of(event), finite(event["angular_velocity_radps"][2]))
        for event in motion if len(event.get("angular_velocity_radps", [])) > 2
    ]
    angular_data = [(stamp, value) for stamp, value in angular_data if stamp and value is not None]
    if angular_data:
        axis.plot([(stamp - base) * 1e-9 for stamp, _ in angular_data],
                  [value for _, value in angular_data], label="odom angular wz",
                  color="tab:green", alpha=0.8)
    correction_data = []
    yaw_data = []
    for event in corrections:
        stamp = stamp_of(event)
        xyz = event.get("translation_xyz", [])
        quaternion = event.get("rotation_xyzw", [])
        if stamp and len(xyz) == 3:
            values = [finite(value) for value in xyz]
            if all(value is not None for value in values):
                correction_data.append((stamp, math.sqrt(sum(value * value for value in values))))
        if stamp and len(quaternion) == 4:
            qx, qy, qz, qw = [finite(value) for value in quaternion]
            if all(value is not None for value in (qx, qy, qz, qw)):
                yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                                 1.0 - 2.0 * (qy * qy + qz * qz))
                yaw_data.append((stamp, yaw))
    if correction_data:
        correction_axis.plot([(stamp - base) * 1e-9 for stamp, _ in correction_data],
                   [value for _, value in correction_data], "o-", color="tab:red",
                   label="map to odom translation magnitude", markersize=2)
    correction_axis.set_ylabel("map to odom translation (m)")
    if yaw_data:
        yaw_axis = correction_axis.twinx()
        yaw_axis.plot([(stamp - base) * 1e-9 for stamp, _ in yaw_data],
                      [value for _, value in yaw_data], color="tab:purple", alpha=0.8,
                      label="map to odom yaw")
        yaw_axis.set_ylabel("map to odom yaw (rad)")
        second_handles, second_labels = correction_axis.get_legend_handles_labels()
        yaw_handles, yaw_labels = yaw_axis.get_legend_handles_labels()
        correction_axis.legend(second_handles + yaw_handles, second_labels + yaw_labels, loc="best")
    else:
        correction_axis.legend(loc="best")
    axis.legend(loc="best")
    axis.grid(True, alpha=0.25)
    correction_axis.grid(True, alpha=0.25)
    correction_axis.set_xlabel("ROS/sensor time relative to first odometry (s)")
    axis.set_title("Velocity and angular velocity")
    correction_axis.set_title("Map to odom correction magnitude and yaw")
    fig.tight_layout()
    fig.savefig(output_path, dpi=140)
    plt.close(fig)
    return True


def read_pcd_xyz(path):
    import numpy as np
    path = Path(path)
    with path.open("rb") as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD header has no DATA line")
            header.append(line.decode("ascii", errors="strict").strip())
            if header[-1].upper().startswith("DATA "):
                break
        values = {}
        for line in header:
            parts = line.split()
            if parts:
                values[parts[0].upper()] = parts[1:]
        fields = values.get("FIELDS", values.get("FIELD", []))
        sizes = [int(value) for value in values.get("SIZE", [])]
        types = values.get("TYPE", [])
        counts = [int(value) for value in values.get("COUNT", ["1"] * len(fields))]
        if not fields or not sizes or not types:
            raise ValueError("PCD header is missing field metadata")
        data_kind = values.get("DATA", [""])[0].lower()
        if data_kind == "ascii":
            import io
            table = np.loadtxt(io.BytesIO(stream.read()), dtype=float)
            if table.ndim == 1:
                table = table.reshape((1, -1))
            offsets = {}
            column = 0
            for field, count in zip(fields, counts):
                offsets[field] = column
                column += count
            points = table[:, [offsets[name] for name in ("x", "y", "z")]]
            return points.astype(float, copy=False)
        if data_kind == "binary_compressed":
            raise ValueError("binary_compressed PCD requires pypcd4; convert it to binary or ASCII first")
        if data_kind != "binary":
            raise ValueError("unsupported PCD DATA mode: " + data_kind)
        point_count = int(values.get("POINTS", ["0"])[0])
        if point_count <= 0:
            dims = [int(value) for value in values.get("WIDTH", ["0"])]
            height = int(values.get("HEIGHT", ["1"])[0])
            point_count = math.prod(dims) * height
        formats = []
        names = []
        for field, size, kind, count in zip(fields, sizes, types, counts):
            if kind == "F":
                code = {4: "<f4", 8: "<f8"}[size]
            elif kind == "I":
                code = {1: "<i1", 2: "<i2", 4: "<i4", 8: "<i8"}[size]
            elif kind == "U":
                code = {1: "<u1", 2: "<u2", 4: "<u4", 8: "<u8"}[size]
            else:
                raise ValueError("unsupported PCD field type: " + kind)
            names.append(field)
            formats.append(code if count == 1 else (code, (count,)))
        dtype = np.dtype({"names": names, "formats": formats})
        points = np.frombuffer(stream.read(point_count * dtype.itemsize),
                               dtype=dtype, count=point_count)
        return np.column_stack([points[name] for name in ("x", "y", "z")]).astype(float)


def read_pgm(path):
    import numpy as np
    data = Path(path).read_bytes()
    position = 0

    def token():
        nonlocal position
        while position < len(data):
            if data[position] in b" \t\r\n":
                position += 1
            elif data[position] == ord("#"):
                newline = data.find(b"\n", position)
                position = len(data) if newline < 0 else newline + 1
            else:
                break
        start = position
        while position < len(data) and data[position] not in b" \t\r\n":
            position += 1
        return data[start:position].decode("ascii")

    magic = token()
    if magic not in ("P5", "P2"):
        raise ValueError("only P5 and P2 PGM are supported")
    width, height, maximum = int(token()), int(token()), int(token())
    if maximum > 255:
        dtype = np.dtype(">u2")
    else:
        dtype = np.uint8
    if magic == "P2":
        values = np.fromstring(data[position:].decode("ascii"), sep=" ", dtype=np.uint16)
    else:
        if position < len(data) and data[position] == ord("\r"):
            position += 1
            if position < len(data) and data[position] == ord("\n"):
                position += 1
        elif position < len(data) and data[position] in b" \t\n":
            position += 1
        values = np.frombuffer(data[position:], dtype=dtype, count=width * height)
    if values.size != width * height:
        raise ValueError("PGM payload size does not match its dimensions")
    image_top_down = values.reshape((height, width))
    return np.flipud(image_top_down), maximum


def read_map_yaml(path):
    path = Path(path)
    values = {}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        values[key.strip()] = value.strip()
    image = values.get("image", "map.pgm").strip("'\"")
    resolution = float(values["resolution"])
    origin_text = values.get("origin", "[0, 0, 0]").strip().strip("[]")
    origin = [float(item.strip()) for item in origin_text.split(",")]
    if len(origin) < 3:
        origin = (origin + [0.0, 0.0, 0.0])[:3]
    return path.parent / image, resolution, origin


def compare_pcd_grid(pcd_path, yaml_path, output_directory, z_min=None, z_max=None):
    import numpy as np
    points = read_pcd_xyz(pcd_path)
    pgm_path, resolution, origin = read_map_yaml(yaml_path)
    grid, maximum = read_pgm(pgm_path)
    selected = np.isfinite(points).all(axis=1)
    if z_min is not None:
        selected &= points[:, 2] >= z_min
    if z_max is not None:
        selected &= points[:, 2] <= z_max
    points = points[selected]
    dx = points[:, 0] - origin[0]
    dy = points[:, 1] - origin[1]
    cosine, sine = math.cos(origin[2]), math.sin(origin[2])
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    cell_x = np.floor(local_x / resolution).astype(np.int64)
    cell_y = np.floor(local_y / resolution).astype(np.int64)
    inside = ((cell_x >= 0) & (cell_x < grid.shape[1]) &
              (cell_y >= 0) & (cell_y < grid.shape[0]))
    x_in, y_in = cell_x[inside], cell_y[inside]
    values = grid[y_in, x_in]
    occupied = values <= max(50, int(maximum * 0.2))
    free = values >= int(maximum * 0.95)
    unknown = ~(occupied | free)
    comparison = {
        "pcd_path": str(pcd_path),
        "grid_yaml": str(yaml_path),
        "grid_pgm": str(pgm_path),
        "pcd_points_selected": int(points.shape[0]),
        "pcd_points_outside_grid": int((~inside).sum()),
        "pcd_points_projecting_to_occupied_cells": int(occupied.sum()),
        "pcd_points_projecting_to_free_cells": int(free.sum()),
        "pcd_points_projecting_to_unknown_cells": int(unknown.sum()),
        "grid_resolution_m": resolution,
        "grid_origin_xy_yaw": origin,
        "grid_width_cells": int(grid.shape[1]),
        "grid_height_cells": int(grid.shape[0]),
        "interpretation": "XY projection only; set z limits to match the intended navigation height band",
    }
    write_summary(output_directory / "pcd_grid_comparison.json", comparison)
    write_csv(output_directory / "pcd_grid_comparison.csv", [comparison])
    try:
        import matplotlib.pyplot as plt
        fig, axis = plt.subplots(figsize=(10, 8))
        axis.imshow(grid, origin="lower", cmap="gray", vmin=0, vmax=maximum,
                    interpolation="nearest")
        if x_in.size:
            stride = max(1, int(math.ceil(x_in.size / 100000)))
            axis.scatter(x_in[::stride], y_in[::stride], s=1, c="red", alpha=0.35)
        axis.set_title("PCD XY projection (red) over saved OccupancyGrid PGM")
        axis.set_xlabel("Grid cell X")
        axis.set_ylabel("Grid cell Y")
        fig.tight_layout()
        fig.savefig(output_directory / "pcd_grid_overlay.png", dpi=150)
        plt.close(fig)
    except ImportError:
        comparison["plot_unavailable"] = "matplotlib is not installed"
        write_summary(output_directory / "pcd_grid_comparison.json", comparison)
    return comparison


def percentile_summary(values):
    finite_values = [float(value) for value in values if math.isfinite(float(value))]
    if not finite_values:
        return {"count": 0, "p50": None, "p95": None, "p99": None, "max": None}
    return {
        "count": len(finite_values),
        "p50": percentile(finite_values, 50),
        "p95": percentile(finite_values, 95),
        "p99": percentile(finite_values, 99),
        "max": max(finite_values),
    }


def load_optimized_keyframe_poses(events):
    poses = {}
    for event in events:
        if event.get("event") != "keyframe_pose_graph":
            continue
        if event.get("graph_stage") != "after_ceres":
            continue
        stamp = as_int(event.get("stamp_ns"))
        raw = event.get("raw_odom_pose_xyz_qxyzw")
        optimized = event.get("optimized_map_pose_xyz_qxyzw")
        if stamp is not None and isinstance(raw, list) and isinstance(optimized, list):
            poses[stamp] = {
                "raw": raw,
                "optimized": optimized,
                "keyframe_id": event.get("keyframe_id"),
                "selection_reason": event.get("selection_reason"),
            }
    return poses


def analyze_rosbag_clouds(bag_path, events, output_directory, wall_box=None, wall_z_range=None):
    try:
        import numpy as np
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        from sensor_msgs_py import point_cloud2
    except ImportError as exc:
        return {"available": False, "reason": "ROS 2 bag Python modules unavailable: %s" % exc}
    if not bag_path.exists():
        return {"available": False, "reason": "bag directory does not exist"}
    poses = load_optimized_keyframe_poses(events)
    if not poses:
        return {"available": False, "reason": "no after-Ceres keyframe poses in backend diagnostics"}
    stage_markers = load_stage_markers(events, output_directory.parent / "meta")
    backend_frame_ids = {
        stamp_of(event): str(event.get("odom_frame", "")).lstrip("/")
        for event in events if event.get("event") == "backend_frame"
    }
    reader = rosbag2_py.SequentialReader()
    storage_id = "sqlite3"
    if (bag_path / "metadata.yaml").exists():
        try:
            metadata_text = (bag_path / "metadata.yaml").read_text(encoding="utf-8", errors="replace")
            storage_match = re.search(r"storage_identifier:\s*([A-Za-z0-9_]+)", metadata_text)
            if storage_match:
                storage_id = storage_match.group(1)
        except OSError:
            pass
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                    output_serialization_format="cdr"))
    message_types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    body_topics = [name for name in message_types if name.endswith("/cloud_registered_body")
                   or name == "/cloud_registered_body"]
    registered_topics = [name for name in message_types if name.endswith("/cloud_registered")
                         and not name.endswith("/cloud_registered_body")]
    if not body_topics:
        return {"available": False, "reason": "cloud_registered_body is absent from bag"}
    body_topic = body_topics[0]
    registered_topic = registered_topics[0] if registered_topics else None
    box = wall_box
    wall_points = {}
    body_pending = {}
    registered_pending = {}
    comparison_rows = []
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        cKDTree = None
    processed_keyframes = 0
    skipped_frames = 0
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in (body_topic, registered_topic):
            continue
        msg = deserialize_message(serialized, message_types[topic])
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        pose_data = poses.get(stamp)
        if pose_data is None:
            continue
        points_iter = point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        points_array = np.asarray(points_iter)
        if points_array.dtype.names:
            points = np.column_stack([points_array[name] for name in ("x", "y", "z")])
        else:
            points = np.asarray(list(points_iter), dtype=float)
        if points.ndim != 2 or points.shape[0] == 0 or points.shape[1] < 3:
            skipped_frames += 1
            continue
        points = points[:, :3]
        optimized = pose_matrix(pose_data["optimized"], np)
        raw = pose_matrix(pose_data["raw"], np)
        if topic == body_topic:
            matrix = optimized
            transformed = apply_transform(points, matrix, np)
            if box:
                inside_wall = ((transformed[:, 0] >= box[0]) & (transformed[:, 0] <= box[2]) &
                               (transformed[:, 1] >= box[1]) & (transformed[:, 1] <= box[3]))
                if wall_z_range:
                    inside_wall &= ((transformed[:, 2] >= wall_z_range[0]) &
                                    (transformed[:, 2] <= wall_z_range[1]))
                selected = transformed[inside_wall]
                if selected.shape[0]:
                    stage = stage_for_stamp(stamp, stage_markers)
                    current = sum(piece.shape[0] for piece in wall_points.get(stage, []))
                    remaining = max(0, 100000 - current)
                    if remaining:
                        stride = max(1, int(math.ceil(selected.shape[0] / remaining)))
                        wall_points.setdefault(stage, []).append(selected[::stride][:remaining])
            processed_keyframes += 1
            stride = max(1, int(math.ceil(points.shape[0] / 4000)))
            body_pending[stamp] = apply_transform(points[::stride], matrix, np)
        else:
            frame = str(msg.header.frame_id).lstrip("/")
            raw_frame = backend_frame_ids.get(stamp)
            if raw_frame and frame != raw_frame:
                continue
            correction = optimized @ np.linalg.inv(raw)
            stride = max(1, int(math.ceil(points.shape[0] / 4000)))
            registered_pending[stamp] = apply_transform(points[::stride], correction, np)
        if cKDTree is not None and stamp in body_pending and stamp in registered_pending:
            first = body_pending.pop(stamp)
            second = registered_pending.pop(stamp)
            distance_a = cKDTree(second).query(first, k=1)[0]
            distance_b = cKDTree(first).query(second, k=1)[0]
            summary = percentile_summary(np.concatenate((distance_a, distance_b)))
            summary.update({
                "stamp_ns": stamp,
                "keyframe_id": poses[stamp]["keyframe_id"],
                "body_point_count": int(first.shape[0]),
                "registered_point_count": int(second.shape[0]),
            })
            comparison_rows.append(summary)
        for pending in (body_pending, registered_pending):
            while len(pending) > 256:
                pending.pop(min(pending))
    write_csv(output_directory / "body_registered_geometry.csv", comparison_rows)
    result = {
        "available": True,
        "body_topic": body_topic,
        "registered_topic": registered_topic,
        "optimized_keyframe_pose_count": len(poses),
        "processed_body_keyframes": processed_keyframes,
        "skipped_frames": skipped_frames,
        "body_registered_comparison_keyframes": len(comparison_rows),
        "nearest_neighbor_analysis_available": cKDTree is not None,
    }
    if wall_box:
        all_wall = [np.vstack(values) for values in wall_points.values() if values]
        wall_summary = []
        if all_wall:
            combined = np.vstack(all_wall)
            center = combined.mean(axis=0)
            _, _, vectors = np.linalg.svd(combined - center, full_matrices=False)
            normal = vectors[-1, :]
            for stage, pieces in sorted(wall_points.items()):
                stage_points = np.vstack(pieces)
                residual = np.abs((stage_points - center) @ normal)
                row = percentile_summary(residual)
                row.update({"stage": stage, "plane_normal_xyz": normal.tolist(),
                            "plane_point_xyz": center.tolist(),
                            "wall_box_xy_m": list(wall_box),
                            "wall_z_range_m": list(wall_z_range) if wall_z_range else None,
                            "thickness_p95_m": 2.0 * row["p95"] if row["p95"] is not None else None})
                wall_summary.append(row)
        write_csv(output_directory / "wall_plane_by_stage.csv", wall_summary)
        if wall_summary:
            result["wall_plane_by_stage"] = wall_summary
            try:
                import matplotlib.pyplot as plt
                fig, axis = plt.subplots(figsize=(10, 5))
                labels = [row["stage"] for row in wall_summary]
                p95 = [row["p95"] for row in wall_summary]
                axis.bar(labels, p95, color="tab:purple")
                axis.set_ylabel("Absolute plane residual P95 (m)")
                axis.set_title("Static wall residual by marked movement stage")
                axis.tick_params(axis="x", rotation=30)
                axis.grid(axis="y", alpha=0.25)
                fig.tight_layout()
                fig.savefig(output_directory / "wall_thickness_by_stage.png", dpi=140)
                plt.close(fig)
            except ImportError:
                result["wall_plot_unavailable"] = "matplotlib is not installed"
        else:
            result["wall_plane_by_stage"] = "no selected wall points found in the ROI"
    return result


def analyze_keyframe_sampling(events, output_directory, stage_markers):
    candidates = [event for event in events if event.get("event") == "keyframe_candidate"]
    rows = []
    for event in candidates:
        stamp = stamp_of(event)
        rows.append({
            "stamp_ns": stamp,
            "stage": stage_for_stamp(stamp, stage_markers),
            "selected": event.get("selected"),
            "keyframe_id": event.get("keyframe_id"),
            "selection_reason": event.get("selection_reason"),
            "distance_from_previous_m": event.get("distance_from_previous_m"),
            "angle_from_previous_rad": event.get("angle_from_previous_rad"),
            "distance_threshold_m": event.get("distance_threshold_m"),
            "angle_threshold_rad": event.get("angle_threshold_rad"),
            "keyframe_count_before": event.get("keyframe_count_before"),
        })
    write_csv(output_directory / "keyframe_sampling.csv", rows)
    selected = [row for row in rows if row["selected"] is True]
    rejected = [row for row in rows if row["selected"] is False]
    by_reason = {}
    for row in selected:
        reason = str(row.get("selection_reason") or "unknown")
        by_reason[reason] = by_reason.get(reason, 0) + 1
    dist_summary = percentile_summary([
        finite(row.get("distance_from_previous_m")) for row in selected
        if finite(row.get("distance_from_previous_m")) is not None
    ])
    angle_summary = percentile_summary([
        finite(row.get("angle_from_previous_rad")) for row in selected
        if finite(row.get("angle_from_previous_rad")) is not None
    ])
    result = {
        "candidate_count": len(rows),
        "selected_count": len(selected),
        "rejected_count": len(rejected),
        "selected_reason_counts": by_reason,
        "selected_distance_from_previous_m": dist_summary,
        "selected_angle_from_previous_rad": angle_summary,
    }
    write_summary(output_directory / "keyframe_sampling_summary.json", result)
    return result


def find_named_file(root, filename):
    matches = sorted(Path(root).rglob(filename))
    return matches[0] if matches else None


def analyze_static_voxel_evidence(root, output_directory):
    paths = sorted(Path(root).rglob("static_voxel_evidence.csv"))
    if not paths:
        return {"available": False, "reason": "static_voxel_evidence.csv not found"}
    decisions = {}
    hit_histogram = {}
    free_histogram = {}
    excluded_candidates = []
    row_count = 0
    retained_count = 0
    excluded_count = 0
    for path in paths:
        with path.open(newline="", encoding="utf-8", errors="replace") as stream:
            for row in csv.DictReader(stream):
                row_count += 1
                decision = row.get("decision", "unknown")
                decisions[decision] = decisions.get(decision, 0) + 1
                retained = row.get("retained") == "1"
                retained_count += int(retained)
                excluded_count += int(not retained)
                hits = as_int(row.get("hit_keyframe_count")) or 0
                frees = as_int(row.get("free_keyframe_count")) or 0
                hit_histogram[str(hits)] = hit_histogram.get(str(hits), 0) + 1
                free_histogram[str(frees)] = free_histogram.get(str(frees), 0) + 1
                if decision in ("below_minimum_hit_frames", "free_space_evidence_dominates"):
                    item = dict(row)
                    item["evidence_file"] = str(path)
                    excluded_candidates.append(item)
    write_csv(output_directory / "static_voxel_excluded_candidates.csv", excluded_candidates)
    result = {
        "available": True,
        "evidence_files": [str(path) for path in paths],
        "voxel_rows": row_count,
        "retained_rows": retained_count,
        "excluded_rows": excluded_count,
        "decision_counts": decisions,
        "hit_keyframe_count_histogram": hit_histogram,
        "free_keyframe_count_histogram": free_histogram,
        "potential_static_structure_candidates_file": "static_voxel_excluded_candidates.csv",
        "interpretation": "These are candidates for review, not proven false negatives; compare against static walls and repeated raw scans.",
    }
    write_summary(output_directory / "static_voxel_summary.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(
        description="Correlate FAST-LIO, TF, OccupancyGrid, backend, motion and map artifacts.")
    parser.add_argument("session", type=Path, help="map_diagnostics_* session directory")
    parser.add_argument("--bag", type=Path, help="rosbag2 directory (default: SESSION/bag)")
    parser.add_argument("--pcd", type=Path, help="optimized_map.pcd (auto-detected when omitted)")
    parser.add_argument("--map-yaml", type=Path, help="saved map.yaml (auto-detected when omitted)")
    parser.add_argument("--wall-box", type=float, nargs=4, metavar=("X_MIN", "Y_MIN", "X_MAX", "Y_MAX"),
                        help="map-frame XY rectangle selecting a known static wall")
    parser.add_argument("--wall-z-range", type=float, nargs=2, metavar=("Z_MIN", "Z_MAX"),
                        help="optional map-frame height band inside the wall ROI")
    parser.add_argument("--pcd-z-min", type=float, help="optional map-Z lower limit for PCD projection")
    parser.add_argument("--pcd-z-max", type=float, help="optional map-Z upper limit for PCD projection")
    args = parser.parse_args()
    session = args.session.expanduser().resolve()
    if not session.exists():
        parser.error("session directory does not exist: %s" % session)
    output_directory = session / "analysis"
    output_directory.mkdir(parents=True, exist_ok=True)
    jsonl_root = session / "csv" if (session / "csv").exists() else session
    events = read_jsonl_files(jsonl_root)
    event_counts = {}
    for event in events:
        kind = event.get("event", "unknown")
        event_counts[kind] = event_counts.get(kind, 0) + 1
    fast = [event for event in events if event.get("event") == "fast_lio_frame"]
    occupancy = [event for event in events
                 if event.get("event") in ("occupancy_grid_frame", "occupancy_cloud_drop")]
    occupancy_frames = [event for event in occupancy if event.get("event") == "occupancy_grid_frame"]
    backend = [event for event in events if event.get("event") == "backend_frame"]
    ndt_rows = [event for event in events if event.get("event") == "ndt_alignment"]
    write_csv(output_directory / "loop_ndt_candidates.csv", ndt_rows)
    correction_rows = [event for event in events if event.get("event") == "map_to_odom_correction"]
    write_csv(output_directory / "map_to_odom_corrections.csv", correction_rows)
    correlations = correlation_rows(fast, occupancy_frames, backend)
    write_csv(output_directory / "frame_correlations.csv", correlations)
    metrics, summary = metric_rows(events)
    anomalies = anomaly_rows(events, metrics)
    write_csv(output_directory / "anomalies.csv", anomalies)
    write_summary(output_directory / "metric_summary.json", summary)
    stage_markers = load_stage_markers(events, session / "meta")
    keyframe_summary = analyze_keyframe_sampling(events, output_directory, stage_markers)
    editor_rows = [event for event in events if event.get("event") == "map_editor_map_received"]
    write_csv(output_directory / "map_editor_map_versions.csv", editor_rows)
    map_messages = [event for event in events if event.get("event") == "occupancy_grid_received"]
    write_csv(output_directory / "occupancy_grid_versions.csv", map_messages)

    notes = [
        "TF returned timestamps do not expose every interpolation sample; use the recorded /tf and /tf_static bag to reconstruct the transform history.",
        "NDT loop detection and Ceres diagnostics are emitted by optimize_and_save_map; their presence does not explain preview-map changes that occurred before that service call.",
        "The current backend still saves the latest live OccupancyGrid snapshot. PCD/PGM overlay therefore measures the existing geometry mismatch; it is not a validation of an optimized-pose-reprojected grid.",
        "The 1 m OR 0.25 rad keyframe thresholds and 3-hit static voxel filter are audited as-is. Excluded voxel rows are review candidates, not confirmed static structure.",
        "Keyframe candidates: %d total, %d selected, %d rejected; NDT alignment records: %d." %
        (keyframe_summary["candidate_count"], keyframe_summary["selected_count"],
         keyframe_summary["rejected_count"], len(ndt_rows)),
    ]
    scan_plot = plot_scan_imu(events, output_directory / "scan_imu_coverage.png")
    motion_plot = plot_motion_and_correction(events, output_directory / "motion_map_correction.png")
    if not scan_plot:
        notes.append("scan_imu_coverage.png was not generated because there were no FAST-LIO frames or matplotlib is unavailable.")
    if not motion_plot:
        notes.append("motion_map_correction.png was not generated because motion/correction events or matplotlib are unavailable.")

    pcd_path = args.pcd.expanduser().resolve() if args.pcd else find_named_file(session / "final_map", "optimized_map.pcd")
    yaml_path = args.map_yaml.expanduser().resolve() if args.map_yaml else find_named_file(session / "final_map", "map.yaml")
    if pcd_path and yaml_path:
        try:
            comparison = compare_pcd_grid(
                pcd_path, yaml_path, output_directory, args.pcd_z_min, args.pcd_z_max)
            notes.append("PCD-to-grid projection: %d points landed in occupied cells, %d in free cells, and %d in unknown cells." %
                         (comparison["pcd_points_projecting_to_occupied_cells"],
                          comparison["pcd_points_projecting_to_free_cells"],
                          comparison["pcd_points_projecting_to_unknown_cells"]))
        except Exception as exc:
            notes.append("PCD/PGM comparison failed: %s" % exc)
    else:
        notes.append("No saved optimized_map.pcd plus map.yaml were found; PCD/PGM projection was skipped.")

    voxel_summary = analyze_static_voxel_evidence(session / "final_map", output_directory)
    write_summary(output_directory / "static_voxel_summary.json", voxel_summary)
    if not voxel_summary.get("available"):
        notes.append(voxel_summary["reason"])
    else:
        notes.append("Static voxel audit: %d evaluated rows; %d retained and %d excluded. Review static_voxel_excluded_candidates.csv against the static-wall ROI." %
                     (voxel_summary["voxel_rows"], voxel_summary["retained_rows"],
                      voxel_summary["excluded_rows"]))
    bag_path = args.bag.expanduser().resolve() if args.bag else session / "bag"
    wall_box = tuple(args.wall_box) if args.wall_box else None
    wall_z_range = tuple(args.wall_z_range) if args.wall_z_range else None
    bag_analysis = analyze_rosbag_clouds(bag_path, events, output_directory,
                                         wall_box, wall_z_range)
    write_summary(output_directory / "cloud_geometry_analysis.json", bag_analysis)
    if not bag_analysis.get("available"):
        notes.append(bag_analysis["reason"])
    if wall_box and bag_analysis.get("available"):
        notes.append("Wall-plane residuals use the selected map-frame ROI and optimized keyframe poses; they measure repeatability in that ROI, not absolute map accuracy.")
    write_report(output_directory / "report.md", summary, event_counts,
                 len(correlations), len(anomalies), notes)
    print("Analysis written to %s" % output_directory)
    print("events=%d fast_lio_frames=%d occupancy_frames=%d backend_frames=%d anomalies=%d" %
          (len(events), len(fast), len(occupancy_frames), len(backend), len(anomalies)))


if __name__ == "__main__":
    main()
