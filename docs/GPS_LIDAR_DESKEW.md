# GPS navigation LiDAR deskew
GPS real-mode bringup starts robot_launch/lidar_deskew when lidar_deskew.ros__parameters.enabled is true in go2w_nav2.yaml. It consumes livox/lidar and mavros/odom (30 Hz expected) and publishes livox/lidar_deskewed with the original lidar frame and scan-end header stamp. FAST-LIO is not launched, no TF or odometry is published by this node. The GPS local costmap switches to the deskewed topic and the physical lidar ray origin. Other modes and use_sim_time=true keep their previous point-cloud source.

The node follows FAST-LIO's MID360 timestamp contract: scalar FLOAT64 absolute nanoseconds, header stamp at scan start. It supports offset_time in nanoseconds as an alternative. It preserves point fields, uses translation interpolation and shortest-path quaternion SLERP with static base-to-lidar extrinsics. Scans lacking valid timestamps, bracketing odometry or TF are dropped; no silent raw-cloud fallback. Odometry resets clear the buffers. The costmap's existing freshness guard remains enabled. GPS drift over a scan or odometry/time-sync errors can still affect accuracy.

The shared physical footprint mask is now enabled at operator-selected base_link Z=0..1.5 m, and the legacy fixed box is disabled (code retained for rollback). This mask rejects every point inside the physical XY polygon and configured Z band, including real objects that intrude into that volume; verify the bounds on stationary hardware before driving.

## Validate without motion
- ros2 topic hz /robot_1/mavros/odom
- ros2 topic hz /robot_1/livox/lidar_deskewed
- ros2 topic echo /robot_1/livox/lidar_deskewed --field header --once
- ros2 param get /robot_1/local_costmap/local_costmap obstacle_layer.pointcloud.topic
- ros2 param get /robot_1/local_costmap/local_costmap obstacle_layer.evidence_self_filter_enabled
- ros2 topic echo /rosout | grep --line-buffered LIDAR_DESKEW
Check cloud freshness, alignment, CPU load and obstacle retention with the robot stopped first. Use lidar_deskew.ros__parameters.enabled: false plus navigation restart to revert GPS to raw input. To revert the mask, disable evidence_self_filter_enabled and enable self_crop_enabled; restart navigation. The math unit test is test/test_lidar_deskew_math.py.
