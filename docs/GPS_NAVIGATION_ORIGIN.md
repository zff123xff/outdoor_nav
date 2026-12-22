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
mavros/gp_origin. The default is true. false is for a simulator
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
- ros2 topic info /robot_1/mavros/set_gp_origin -v (no navigation publisher)
- ros2 topic info /robot_1/odom -v (one publisher, nav2_input_bridge)
- ros2 topic echo /robot_1/navigation/gps_origin_ready --once
- ros2 topic echo /robot_1/navigation/localization_status --once
- ros2 topic echo /robot_1/odom --once
- ros2 run tf2_ros tf2_echo robot_1/odom robot_1/base_link

Run the ROS integration test and compare aligned odom, TF and real GPS goals
before live motion. Rebuild nav2_input_bridge, robot_launch and outdoor_operator
from the same project overlay.

MAVROS launch retains the distinct container, router, UAS and plugin node
names using node-scoped namespace remaps. It appends a per-robot parameter
file for the actual local_position plugin (frame_id and tf.frame_id =
<ns>/odom, tf.child_frame_id = <ns>/base_link, tf.send=false). The raw
Odometry message retains the FCU-local ENU pose; only the bridge applies
the numerical FCU-to-navigation reference transform. No global node-name
remap or static robot_1 frame is used. The original odom and origin topic
names remain through explicit remaps; other plugin APIs use their native
ROS 2 paths, not accidental flat names from duplicate nodes.
Stationary checks: `ros2 node list | grep mavros`, then
`ros2 param get /robot_1/mavros/local_position frame_id` and
`ros2 topic echo /robot_1/mavros/odom --once`; verify the message parent
and child, origin readiness, state and actual GPS rate before motion.
This does not resolve the existing process-wide MAVLink /uas1 transport
collision when multiple FCUs run in the same DDS domain.

Origin retrieval: the hardware-owned mavros_global_rate node also sends
read-only MAV_CMD_REQUEST_MESSAGE (512), param1=49 (GPS_GLOBAL_ORIGIN), via
mavros/cmd/command (legacy mavros/command fallback). It attempts immediately
on fresh FCU connection, then at most every 5 s while heartbeats are fresh,
independently of the 30 Hz GPS rate verification. One pending command at a
time; time out after 8 s and cancel locally on disconnect. The read polling
continues even after success because a late-starting navigation subscriber
requires a fresh origin message. ACK is not proof of receipt or readiness;
the existing bridge checks the actual origin, source timestamp and FCU
state. Polling does not write an EKF origin, reset the navigation latch,
or relax any timestamp/position safety condition.
