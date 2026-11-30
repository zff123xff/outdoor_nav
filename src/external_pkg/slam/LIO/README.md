# Go2-W LIO integration boundary

The open-source [FAST-LIO](https://github.com/hku-mars/FAST_LIO) `ROS2` branch
is checked out in `FAST_LIO/` with its pinned `ikd-Tree` submodule. Its ROS
package name is `fast_lio`. TF output and the MID360 PointCloud2 handler have
been adapted. The Livox ROS 2 driver from the source workspace is now present
in `src/driver/livox_ros_driver2`; both packages build in this workspace, and
`build.sh` includes them by default.

## Required runtime contract

| Direction | ROS interface | Meaning |
|---|---|---|
| Input | `/<ns>/livox/lidar` (`sensor_msgs/msg/PointCloud2`) | Timestamped MID360 samples from one physical driver (`xfer_format=0`, FAST-LIO `lidar_type=4`) |
| Input | `/<ns>/livox/imu` (`sensor_msgs/msg/Imu`) | IMU from the same sensor time base |
| Output | `/<ns>/odom` (`nav_msgs/msg/Odometry`) | Required adapted 3D pose in `ns/odom`, child `ns/base_link`; upstream `/Odometry` uses `camera_init`/`body` and does not fill twist |
| Output | `/<ns>/slam/occupancy_grid` (`nav_msgs/msg/OccupancyGrid`) | Live 2D projection of registered scans, including observed free and occupied cells |
| Output | `/<ns>/slam/map_pose` (`nav_msgs/msg/Odometry`) | Robot pose in the occupancy grid's `ns/map` coordinate frame |

The LIO package must **not publish TF**. A separate navigation adapter owns
the dynamic `ns/odom` to `ns/base_link` transform and checks odometry freshness
and validity. Other components own `ns/map` to `ns/odom` and the calibrated
`ns/base_link` to `ns/livox_frame` static transforms. No GPS, MAVROS or PX4
origin is required for LiDAR mapping indoors or outdoors.

The checked-out FAST-LIO source publishes relative `Odometry` and
`cloud_registered_body` topics with frames `camera_init` and `body`; its TF
broadcast has been removed. Its MID360 YAML uses relative Livox input topics
and the PointCloud2 handler. Adapt the frames and robot
extrinsics before enabling `lidar_mapping` or `map_road_network`. The
`lio_backend/` package can consume its odometry and body cloud for new-map
creation, old-map incremental updates, and saved-map localization; see its
README. Both LiDAR system launches remain blocked by the remaining navigation,
namespace, sensor-frame, and TF integrations. A build does not establish
hardware data reception or localization quality.

`lio_backend/slam.launch.py` starts `slam_occupancy_grid_node` alongside
FAST-LIO and the backend. It projects `cloud_registered` scans into a bounded
2D grid for `map_editor`; for an existing PCD it waits until `map_to_odom` is
available before writing cells. Start the UI separately in the same ROS
domain with `ros2 launch map_editor map_editor.launch.py
robot_namespace:=<ns>`. The editor subscribes to the two output topics above;
its bottom status line reports the grid origin and robot pose.
