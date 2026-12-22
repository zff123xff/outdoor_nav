# GPS navigation origin (real robot)

The FCU's EKF reference is independent from the navigation session reference.
ArduPilot Rover does not let SET_GPS_GLOBAL_ORIGIN replace an initialized
origin. GPS navigation no longer launches auto_set_gp_origin or sends origin
writes. Hardware/MAVROS remains running when navigation stops.

Set reference_latitude, reference_longitude and reference_altitude (WGS84
ellipsoid height as reported by MAVROS) in the existing navigation YAML before
starting navigation. The front end and legacy GPS goals continue using that
reference. It is immutable for a running aligned real navigation session.

The historical launch flag use_auto_origin:=true now enables **read-only**
alignment: nav2_input_bridge consumes mavros/odom, mavros/state and
mavros/global_position/gp_origin. The default is true. false is for a simulator
that already publishes navigation-aligned ENU odometry. The real GPS composition
does not start a second odom relay; the bridge publishes reliable odom and the
matching odom -> base_link transform. map -> odom remains identity.

The aligned pose uses a rigid planar transform (spherical navigation projection,
grid yaw, height difference), retains roll/pitch, rotates pose covariance and
does not modify base-frame twist. It is a local approximation to the FCU's
projection, limited to origins within 5 km. Validate actual horizontal residual
against GPS on site before allowing motion. The fixed 5 m per-sample position
jump threshold and 3 s FCU heartbeat timeout are configurable startup-only
engineering defaults, not full estimator reset detection.

Readiness is false until fresh FCU state, origin and valid odometry are available.
A detected origin change, FCU disconnect/heartbeat expiry, backward odometry
timestamp or position jump latches a fault and stops aligned output; restart
navigation only after verifying the source. The coordination velocity gate
requires the origin readiness heartbeat. Existing GPS quality and obstacle
checks are not relaxed. Raw mavros/odom is left unchanged.

Stationary verification:
- ros2 topic info /robot_1/mavros/global_position/set_gp_origin -v (no navigation publisher)
- ros2 topic info /robot_1/odom -v (one publisher, nav2_input_bridge)
- ros2 topic echo /robot_1/navigation/gps_origin_ready --once
- ros2 topic echo /robot_1/navigation/localization_status --once
- ros2 topic echo /robot_1/odom --once
- ros2 run tf2_ros tf2_echo robot_1/odom robot_1/base_link

Run the ROS integration test and compare aligned odom, TF and real GPS goals
before live motion. Rebuild nav2_input_bridge, robot_launch and outdoor_operator
from the same project overlay.
