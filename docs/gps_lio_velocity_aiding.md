# GPS-mode LIO velocity aiding (phase 1, experimental)

GPS navigation still consumes MAVROS odometry and its existing GPS deskew output;
mapping and PCD modes still start their own FAST-LIO and backend with the existing
TF contract. No new dynamic TF, no GPS position replacement and no automatic FCU
parameter writes. Optional GPS-only FAST-LIO owns its private estimator observation
topic `gps_lio/odometry` (its local coordinate label is not a TF), disables cloud/path
publication and PCD accumulation, and stops with the navigation launch. Disabled by default.

## Bringup (Humble/source-unified workspace)

Build affected Python packages in the existing workspace:
```sh
colcon build --symlink-install --packages-select robot_launch outdoor_operator
source install/setup.bash
```

Restart the existing hardware/MAVROS service to load the added `gps_status` and
`vision_speed` plugins. Leave motor control disabled during initial tests.
Start Operator with the normal arguments plus `enable_lio_velocity_aiding:=true`;
the manager passes this only to GPS navigation. Alternatively, append the same
argument to a navigation-only real.launch.py command (existing hardware running).
Do not run both Operator-owned and manual navigation stacks.

```sh
ros2 topic echo /robot_1/mavros/gpsstatus/gps1/raw --once
ros2 topic echo /robot_1/lio_velocity/status
ros2 topic hz /robot_1/gps_lio/odometry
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

Bridge observes only fresh successful LIO scan outputs, checks stamp, covariance,
speed, gyro rate, yaw agreement, heartbeat and >=4Hz valid speed for >=0.8s.
Sends original observation stamps and ENU velocity/covariance; MAVROS converts to NED.
The bridge starts monitor-only; no external velocity reaches FCU until explicitly enabled.
Loss of validity disarms the stream and requires a new explicit enable. A time gap resets
heading alignment; a backward LIO time stamp requires restart. No fake zero measurements.

```sh
ros2 service call /robot_1/lio_velocity/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /robot_1/lio_velocity/enable std_srvs/srv/SetBool "{data: false}"
```

Only enable after bench validation and confirming the FCU has a safe GPS-primary
velocity configuration (GPS still supplying position and velocity; additional
ExternalNav velocity source and FuseAllVelocities only if confirmed supported by
the installed ArduPilot firmware). Do not switch the primary velocity source to
ExternalNav alone for this lifecycle: stopping navigation stops the stream, and
the bridge does not automatically change EKF sources. Check FCU logs/innovations
for actual acceptance; ROS publication alone is not fusion. Restore GPS-only
parameters in Mission Planner before normal operation if behavior is uncertain.
Compare raw GPS, FCU global position, and preview in manual, low-speed stop/return
tests only after both the hardware reference and fallback behavior are verified.
