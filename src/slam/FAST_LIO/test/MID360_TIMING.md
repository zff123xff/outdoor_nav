# MID360 PointCloud2 timing contract

This fix applies only to `preprocess.lidar_type = 4` (MID360 PointCloud2).
CustomMsg (`lidar_type = 1`) and other LiDAR paths keep their existing behavior.
The checked-in `config/mid360.yaml` still selects CustomMsg; the hardware driver
launch uses `xfer_format = 0` (PointCloud2). Deployment must select matching input
formats. This change deliberately does not switch existing launch configurations.

Local driver evidence:

- `livox_ros_driver2/src/comm/pub_handler.cpp`: packet point intervals are converted
  to nanoseconds; point `offset_time` is actually `pkt.time_stamp + i * interval`.
  `GetLidarBaseTime()` returns the first raw point's timestamp.
- `src/comm/comm.h`: packed `LivoxPointXyzrtlt` has a double timestamp.
- `src/lddc.cpp`: PointCloud2 timestamp is FLOAT64 at byte offset 18; its value is
  the above absolute timestamp. ROS 2 header stamp is `rclcpp::Time(pkg.base_time)`.
  PTP/GPS packet times are used directly; otherwise this Linux driver uses host
  high-resolution-clock epoch counts. This is distinct from CustomMsg, whose
  publication subtracts the base time.

FAST-LIO converts `(timestamp - double(header_ns)) * 1e-6` to milliseconds in
curvature. The generic `timestamp_unit` setting is not applied a second time.
Float64 epoch-nanosecond precision is inherited from the driver (roughly 256 ns
at present epoch values). It cannot restore nanoseconds lost before publication.
Point coordinates, intensity and curvature are copied together. MID360 retains
its existing geometric filtering behavior; this fix does not introduce new
point-count decimation. Raw maximum duration is saved before filtering, queued
with the scan's timing record, and used by synchronization. Neither input order,
filtered final points nor historical mean scan duration changes the end time.
UndistortPcl still sorts complete points by curvature and divides by 1000 once.

Missing/wrong FLOAT64 timestamp fields reject the frame. Individual nonfinite or
out-of-range point times are omitted while valid timed points and the raw scan
duration are retained; no azimuth fallback or offset clamping is used. Logs are
throttled to five seconds with a steady clock. Zero-duration scans are rejected.

Synchronization waits for a right IMU bracket at scan end. Propagation clips real
sample intervals to the previous filter endpoint and scan end, interpolates both
boundaries, and retains the right-bracket sample for the next interval. The MID360
path has a persistent pose history for overlapped scan prefixes. It stores actual
timestamps, pose, velocity and motion values, bounded by `imu_history.duration_s`
(default 0.5 s) and `imu_history.max_nodes` (default 256). Bounded raw IMU samples
retain a left boundary sample and the available right bracket. Deskew queries the
history together with newly propagated poses; only points outside trajectory
coverage are omitted. A successful LiDAR update rigidly aligns the history to
the posterior endpoint, a short-horizon pose correction rather than historical
state smoothing. A failed update retains the prediction-only trajectory. Reset
and confirmed IMU discontinuity invalidate the cache. Cached poses are never
replayed through ESIKF. ESIKF propagation and bias equations are unchanged.

`mid360_timing` also runs synthetic C++ checks against the production history and
interval-clipping code: 100 scans at 5 ms and 20 ms overlap, full coverage without
point omission, posterior correction continuity, local omission when history is
insufficient, bounded history after a simulated long run, and strictly forward,
non-repeated propagation intervals. These checks do not constitute full ROS
runtime, actual ESIKF motion-accuracy or hardware validation. Persistent drift
has not been proven resolved.

## Validation

Build `fast_lio` with `-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON`, then run:

```sh
ctest --test-dir build/fast_lio --output-on-failure
```

`mid360_timing` constructs the driver's actual packed PointCloud2 layout and tests
absolute epoch times, unaligned FLOAT64 fields, unordered points, a filtered
maximum-time point, line IDs outside N_SCANS, point/intensity/time association,
short frames, missing/wrong/count-mismatched fields, truncated payloads,
NaN/Inf, relative-time input, negative offsets and excessive duration. Tests call
real preprocessing code. The tests are synthetic component tests and source
integration checks; they do not constitute real hardware validation. Persistent
drift has not been proven resolved.
