# Committed map <- odom relation, not a new TF publisher.
# correction.header.stamp is the actual accepted sensor observation time.
# valid_until is the backend's absolute ROS-time validity deadline; zero means no timeout.
# epoch changes when the old localization is revoked (reload/relocalization).
geometry_msgs/TransformStamped correction
builtin_interfaces/Time valid_until
uint64 epoch
bool valid
