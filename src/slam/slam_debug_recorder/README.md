# slam_debug_recorder

Task 8 CSV recorder for the degeneracy / SportModeState fusion debug system.

The node subscribes to:

- `/{ns}/lio_degeneracy` → `degeneracy.csv`
- `/{ns}/lio_debug_info` → `gating.csv`, `zupt.csv`, and the query columns of
  `time_sync.csv` (published by FAST-LIO when `publish_debug_info=true`; the
  debug launch enables it)
- `/{ns}/Odometry` → `odom.csv`
- `/lf/sportmodestate` → `time_sync.csv` (raw timing + timeout rows)

It owns all CSV I/O; FAST-LIO must never write CSV from its main thread.

## Run

```bash
ros2 run slam_debug_recorder slam_debug_recorder --ros-args \
  -p output_dir:=$HOME/slam_debug_data/session/csv \
  -p namespace:=robot_1 \
  -p sport_topic:=/lf/sportmodestate
```

Or use the full recorder (`scripts/debug_record.sh`), which also handles the
minimal SLAM launch, rosbag, metadata and graceful shutdown.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `output_dir` | (required) | CSV directory |
| `namespace` | `robot_1` | Prefix for relative topic names |
| `degeneracy_topic` | `lio_degeneracy` | Relative to namespace |
| `odom_topic` | `Odometry` | Relative to namespace |
| `debug_topic` | `lio_debug_info` | Relative to namespace |
| `sport_topic` | `/lf/sportmodestate` | Absolute |
| `csv_max_mb` | `200` | Rotation threshold per file |
| `flush_each_row` | `true` | Flush every row |
| `sport_timeout_s` | `0.3` | Timeout row threshold |
| `debug_suppress_sport_s` | `2.0` | Suppress raw sport rows while debug info is fresh |

## Pose view

The package ships `rviz/pose_debug.rviz`, a debug-specific RViz config that
shows the namespaced TF (`odom -> base_link`), `/Odometry`, the `/path`
trajectory and `/cloud_registered`. `scripts/debug_record.sh start --rviz`
starts it as a separate process; `scripts/debug_record.sh view` attaches it to
a running session without touching the recording.

CSV schemas and the directory layout are documented in
[`docs/debug_record.md`](../../../docs/debug_record.md).
