# Go2-W LIO integration boundary

The [FAST-LIO](https://github.com/hku-mars/FAST_LIO) ROS 2 source is checked
in `FAST_LIO/`, with `ikd-Tree` source tracked directly by the workspace. Its ROS package name
is `fast_lio`. The MID360 PointCloud2 handler and public frame parameters are
adapted for this workspace. The Livox ROS 2 driver is in
`src/driver/livox_ros_driver2`.

## Required runtime contract

| Direction | ROS interface | Meaning |
|---|---|---|
| Input | `/<ns>/livox/lidar` (`sensor_msgs/msg/PointCloud2`) | Timestamped MID360 samples from one physical driver (`xfer_format=0`, FAST-LIO `lidar_type=4`) |
| Input | `/<ns>/livox/imu` (`sensor_msgs/msg/Imu`) | IMU from the same sensor time base |
| Output | `/<ns>/Odometry` (`nav_msgs/msg/Odometry`) | FAST-LIO IMU-origin pose and twist in `ns/odom`, child `ns/imu_link` |
| Output | `/<ns>/cloud_registered_body` (`sensor_msgs/msg/PointCloud2`) | Deskewed source cloud in `ns/imu_link` for matching and keyframes |
| Output | `/<ns>/cloud_registered` (`sensor_msgs/msg/PointCloud2`) | Registered cloud in `ns/odom` for the occupancy projection |
| Output | `/<ns>/odom` (`nav_msgs/msg/Odometry`) | Optional bridge output at the base origin, frame `ns/odom`, child `ns/base_link` |
| Output | `/<ns>/slam/occupancy_grid` (`nav_msgs/msg/OccupancyGrid`) | Live 2D projection of registered scans, including observed free and occupied cells |
| Output | `/<ns>/slam/map_pose` (`nav_msgs/msg/Odometry`) | Robot pose in the occupancy grid's `ns/map` coordinate frame |

FAST-LIO publishes no TF. `nav2_input_bridge` is the sole publisher of dynamic
`ns/odom` to `ns/base_link`; it obtains `T_base_imu` from TF and derives
`T_odom_base = T_odom_imu * inverse(T_base_imu)`. The selected global
localization mode owns `ns/map` to `ns/odom`: the PCD correction adapter,
AMCL, or the GPS alignment publisher. Navigation launch publishes the physical
static mounts `ns/base_link` to `ns/livox_frame` and `ns/livox_frame` to
`ns/imu_link` from the shared `go2w_nav2.yaml` configuration.

FAST-LIO's public `common.odom_frame` and `common.body_frame` are configured as
`ns/odom` and `ns/imu_link`. Its native IMU odometry remains an internal data
interface; no `odom` to `imu_link` TF is published. The launch reads the
physical mounts from the shared configuration, supplies the inverse
`T_imu_livox` required by FAST-LIO, and disables online extrinsic estimation.
The backend consumes the deskewed IMU-frame cloud for matching, map creation,
incremental updates, and saved-map localization; see `lio_backend/README.md`.
A successful build does not establish hardware data reception or calibration
accuracy.

`lio_backend/launch/slam.launch.py` starts `slam_occupancy_grid_node` alongside
FAST-LIO and the backend. It queries TF2 at each cloud's timestamp to project
the physical sensor cloud into `ns/map`. `pcd_to_grid` preserves its XY
projection when the source PCD already follows the gravity-aligned map
convention. Start `map_editor` separately in the same ROS domain with
`ros2 launch map_editor map_editor.launch.py robot_namespace:=<ns>`.
