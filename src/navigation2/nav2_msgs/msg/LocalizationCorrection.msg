# Committed map <- odom relation, not a new TF publisher.
# correction.header.stamp is the actual accepted sensor observation time.
# valid_until is the backend's absolute ROS-time validity deadline; zero means no timeout.
# epoch changes when the old localization is revoked (reload/relocalization).
geometry_msgs/TransformStamped correction
builtin_interfaces/Time valid_until
uint64 epoch
bool valid
# Anchor = IMU position at the accepted observation, expressed in child_frame_id.
# Covariance at that anchor, in parent axes [dx,dy,dz,rx,ry,rz] (m, rad),
# row-major. Includes NDT uncertainty only, not the local LIO posterior.
geometry_msgs/Point anchor
float64[36] covariance
