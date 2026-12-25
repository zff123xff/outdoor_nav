# GPS / PCD map calibration

The independent read-only tool `scripts/calibrate_gps_map.py` fits a planar
rigid transform from saved PCD map coordinates to GPS ENU. It does **not**
publish robot commands, change FCU origin, modify TF, or start/stop navigation.
The result is a separate JSON fragment for future GPS-road navigation integration;
the current GPS navigation launch and existing GPS point files are unchanged.

## Capture

1. Load the intended PCD in network_nav, complete NDT relocalization and verify
   the map/robot overlay. Verify GPS/RTK quality (prefer fixed), valid timestamps,
   and the GPS position's reference point. The default fused topic is
   `/robot_1/mavros/global_position/global`. NavSatFix status/covariance are not
   proof of RTK fixed.
2. Source ROS and the project install overlay. Keep the robot stopped at each
   sample location for the complete sampling window. Stop active navigation
   tasks; move between points under supervised manual control. Use at least
   three well-separated positions (prefer four or more in different directions,
   10–30 m or more apart).
3. Repeat the capture command at each position, using the same sample file,
   map ID (the exact selected PCD path), ROS namespace, topic and lever arm.

```bash
cd ~/ww/outdoor_nav_1111
source install/local_setup.bash
python3 scripts/calibrate_gps_map.py capture \
  --map-id /absolute/path/to/optimized_map.pcd \
  --samples gps_map_samples.json
```

The default lever arm assumes GPS position is at base_link. If the position
reference (FCU or antenna, as applicable) is offset from base_link, measure the
FLU offset in metres and specify the same
`--gps-offset X Y Z` on **every** capture. The TF quaternion rotates it into
the PCD frame. Do not apply antenna compensation twice if the fused GPS fix
already compensates it.

The node requires `backend_status=localization_committed`, a fresh
`navigation/localization_ready=true`, and map-to-base TF at the GPS message's
original timestamp. It checks horizontal covariance when available and rejects
unstable capture windows. The default requires known covariance, and
`--allow-unknown-covariance` is an explicit override only after manual GPS
quality verification. Each accepted sample appends one averaged point.

## Solve offline

```bash
python3 scripts/calibrate_gps_map.py solve \
  --samples gps_map_samples.json \
  --output gps_map_calibration.json
```

A new output file is required; the original sample/waypoint file is never
overwritten by solve. Default minimum baseline is 10 m and horizontal RMS
limit is 0.5 m (maximum individual residual 1 m). Inspect the reported
residuals, and preferably independently check additional points before using
the calibration for motion. The vertical component is based on GPS heights
and map Z; use consistent ellipsoid/altitude datum and inspect vertical RMS.

The solver finds a unit-scale rotation and translation, then changes the
ENU reference to the inferred map origin. Output fields:

- `reference_origin`: latitude, longitude, altitude of the PCD map origin.
- `map_yaw_deg`: counterclockwise rotation **from map to ENU**, measured
  relative to east; ENU XY = R(yaw) map XY. To convert GPS ENU to map apply
  the inverse rotation. Map X pointing north is +90 degrees.
- `calibration`: map ID, GPS source/lever arm, count, baseline and residuals.

The tool relies on correct PCD selection (map ID is a user-supplied label),
the same physical reference for pose and GPS, and a fixed map geometry.
The solution is not valid after rebuilding/rotating the map or changing its
origin. This tool provides the data for later integration; it does not yet
merge the result into existing GPS JSON or enable GPS road planning.

## Tests

```bash
python3 -m unittest discover -s tests -p test_gps_map_calibration.py
```

These synthetic tests exercise yaw, translation, bad-point rejection and
lever-arm rotation. Real ROS data collection and robot tests are separate.
