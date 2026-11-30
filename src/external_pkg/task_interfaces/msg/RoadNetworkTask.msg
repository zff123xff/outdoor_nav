uint8 MAP_POSE=1
uint8 NODE_ID=2
uint8 GPS=3

# The map identity must match the loaded, validated map bundle.
string map_id
string map_version
# Exactly one target is selected by target_type. GPS requires georeferencing.
uint8 target_type
geometry_msgs/PoseStamped target_pose
int64 target_node_id
sensor_msgs/NavSatFix target_gps
bool allow_goal_snap
float64 max_snap_distance_m
