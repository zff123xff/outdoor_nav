# Recovery quality and commit acceptance

`RecoveryQualityConfig` in `include/recovery_commit.hpp` is the single source
for acceptance thresholds. ROS parameters under `recovery.quality.*` may tune
these values for a sensor profile.

Defaults are conservative engineering limits intended to reject obvious
failure modes, not certified MID360 performance limits. The geometric ratio is
the normalized smallest to largest point-to-plane information eigenvalue; the
minimum plane count and 0.15 m mean residual follow the existing recovery
matcher's correspondence quality limits. Five independent scans over at least
0.4 s are required so a single scan cannot release the estimator. The 0.015 s
LiDAR age bound matches the configured normal IMU cadence; degraded-gap
propagation clears the acceptance window. Speed (3 m/s), acceleration
(3 m/s^2), angular rate (2 rad/s), position innovation (0.15 m), gyro bias
(0.2 rad/s), accelerometer bias (2 m/s^2), and gravity tilt (0.2 rad) are
broad operational sanity bounds. Covariance must be finite, symmetric, and
positive semidefinite within numeric tolerance. These limits require real
sensor validation before field use.

`RecoveryCommitSnapshot` contains the candidate's complete 23-state and
23x23 covariance, propagation context (including boundary sample, raw IMU and
pose history), consumed scan cursor, last LiDAR-constrained time, generation,
and frame ID. `ImuRuntimeSnapshot` also covers initialization flags, timing
fields, and diagnostics. Formal filter function pointers, iteration limits,
manifold metadata, calibration and logging stream stay attached to the formal
object. The initialized state loader checks manifold metadata and copies the
state without calling `init_dyn_share()`.

The timer, sensor callbacks and map publisher share one callback mutex; sensor
queue access follows it in lock order. The commit stages its new IMU processor
and queue before changing the formal filter. State/covariance/IMU injected
failures restore the old formal state and covariance and leave the old IMU
processor, cursor and tree untouched. Only a successful transaction retires
recovery scans and sets `kRunning`, which is the sole transition that releases
normal map updates.

Synthetic tests exercise the rollback and repeated recovery paths. They do not
calibrate thresholds or replace hardware validation.
