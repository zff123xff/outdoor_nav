# Hardware-owned LIO velocity aiding (phase 1, PX4 1.16 experimental)

The hardware launch starts `fast_lio_gps` and `lio_velocity_bridge` by default.
The auxiliary estimator publishes private `gps_lio/odometry`, its propagation
seed and IMU-body deskewed cloud. It does not publish navigation Odometry or TF,
save PCDs or open legacy runtime logs. Mapping/PCD navigation starts an
independent `fast_lio` with its existing topic and TF contract. Both consume the
same MID360 inputs, with shared physical mount calibration. GPS navigation
uses MAVROS odometry and the auxiliary cloud for the local costmap/readiness;
it does not own either auxiliary process. No FCU parameter writes are automatic.

## Bringup (Humble/source-unified workspace)

Build the affected packages:
```sh
colcon build --symlink-install --packages-select fast_lio robot_launch outdoor_operator nav_coordination --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Stop navigation and disable any active external velocity stream before restarting
hardware. Restart the existing hardware service, then Operator.
Hardware alone defaults to `enable_lio_velocity_aiding:=true`, controlling
both auxiliary FAST-LIO and its bridge. Operator defaults to
`use_gps_lio_cloud:=true` and passes that setting (true or false) only to GPS
navigation to select its obstacle cloud, not to start/stop a LIO. Neither
switch enables FCU velocity streaming.

For manual `real.launch.py`, `use_gps_lio_cloud:=auto` defaults to true in
physical GPS navigation with an external MID360 (`use_mid360:=false`) and
false for legacy embedded-MID360/simulated runs and LiDAR modes. Explicit
`use_gps_lio_cloud:=true` selects the running hardware auxiliary; no fallback
if it is missing. To keep the auxiliary active but use legacy GPS deskew,
set only Operator's `use_gps_lio_cloud:=false`. To disable the auxiliary as
well, additionally set hardware's `enable_lio_velocity_aiding:=false`.
The old navigation-side parameter name is no longer supported. If overriding
`params_file`, use the same physical mounts on hardware and Operator; GPS startup
checks the running auxiliary's mounts. Keep motor control disabled in initial tests.
The bridge is monitor-only at boot; a manually enabled valid stream remains
active across mode changes until explicitly disabled or invalidated by its watchdog.
Do not run both Operator-owned and manual navigation stacks.

```sh
ros2 topic echo /robot_1/mavros/gpsstatus/gps1/raw --once
ros2 topic echo /robot_1/lio_velocity/status
ros2 topic hz /robot_1/gps_lio/odometry
ros2 topic hz /robot_1/gps_lio/imu_propagation_seed
ros2 topic hz /robot_1/livox/imu
ros2 topic hz /robot_1/lio_velocity/preview
ros2 topic echo /robot_1/lio_velocity/preview --once
```

Select `gps_receiver: 2` in the navigation YAML if the dual-antenna heading is
published as GPS2_RAW instead. Must be valid vehicle yaw in centidegrees (not COG);
0 and 65535 are unavailable, 36000 is north. Configure `base_reference_xyz` (metres,
base FLU) to the FCU velocity reference point; default is the base origin, not a
measured Pixhawk mounting location. Check antenna offsets/heading calibration.
Keep stationary until five distinct consistent heading observations spanning >=0.5s
are acquired, and confirm the preview agrees with known east/north displacements and
rotation-in-place, including lever arm. A fresh GPS heading is required continuously
in this trial; request a suitable raw GPS stream rate (5–10Hz is a starting point)
if preview is intermittent. Never substitute course-over-ground or fused FCU velocity.
Sample thresholds are trial values, not hardware-certified.

FAST-LIO publishes the unchanged scan-rate Odometry only after a successful
LiDAR update; the MID360's nominal scan rate is 10 Hz, not a guaranteed estimate
rate. The opt-in `gps_lio/imu_propagation_seed` additionally carries that posterior's
biases, gravity, normalized acceleration scale, boundary raw samples and variance
estimates. The Python bridge buffers up to 256 actual MID360 IMU samples, replays
samples newer than each posterior and propagates at each subsequent IMU timestamp.
It uses midpoint gyro and endpoint-averaged gravity-compensated acceleration;
velocity covariance is conservatively inflated with time, attitude/bias/gravity
uncertainty, and an engineering noise floor (not an exact 23-state covariance).
The bridge requires fixed sensor time offset, rejects gaps >15 ms and propagation
>250 ms from the posterior, and rejects observations >100 ms old. Target output
is nominally 40 Hz; actual sustained sample and wall-clock rate must reach 30 Hz
for >=0.8 s. No resending old samples, synthetic timestamps, or fake zero speed.
If the scan estimator falls behind, the bridge may disarm rather than fill gaps.

The preview is ENU velocity. PX4 output is `nav_msgs/Odometry` on
`mavros/odometry/out` with body FLU velocity at the configured reference point,
finite attitude and unavailable (NaN) position. MAVROS's standard odometry plugin
converts body FLU to BODY_FRD and sends MAVLink ODOMETRY; only the velocity
measurement is intended for fusion. MAVROS publishes namespace-scoped static
axis-convention leaves (map_ned, odom_ned, base_link_frd), no dynamic TF changes.
The bridge checks those required transforms and exactly one MAVROS subscriber.
Do not enable external position or yaw fusion. Verify actual PX4 reception and
body-frame velocity/variance in ULog before driving. This message path has not
been validated on the target firmware or ROS install.

The bridge starts monitor-only; no external velocity reaches FCU until explicitly
enabled. Loss of validity disables the stream and requires manual re-enable.

```sh
ros2 service call /robot_1/lio_velocity/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /robot_1/lio_velocity/enable std_srvs/srv/SetBool "{data: false}"
```

Only enable on a secured, stationary robot after bench validation. Back up
the QGC parameters. On PX4 1.16, `EKF2_EV_CTRL=4` selects only external 3D
velocity. Preserve existing GNSS position and velocity inputs. Verify
`EKF2_EV_POS_X/Y/Z` is consistent with the actual reference point sent by the
bridge (avoid counting the lever arm twice), and inspect actual delay before
adjusting `EKF2_EV_DELAY`. No automatic FCU parameter writes are made. Check
ULog external-vision velocity acceptance/innovations, GNSS status, and fallback
when stopping the bridge. A ROS publish rate is not proof of EKF fusion.
Restore GPS-only parameters before normal operation if behavior is uncertain.

Compare raw GPS, FCU global position, and preview in manual, low-speed stop/return
tests only after both the hardware reference and fallback behavior are verified.
