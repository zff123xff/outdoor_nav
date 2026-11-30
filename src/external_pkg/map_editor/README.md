# ROS 2 map editor

This package carries the Qt route and raster editor from `~/ww/map_editor` into
the workspace and adds a ROS 2 bridge for live 2D mapping data. It displays a
live `nav_msgs/msg/OccupancyGrid`, the matching robot pose, the grid origin,
and the existing editable topology. It does not render the 3D point cloud.
The robot overlay also follows `map -> base_link` TF when GPS navigation or
2D AMCL does not publish `slam/map_pose`.

## Physical robot workflow

Build and source the workspace in both terminals. Start the hardware once:

```bash
bash launch_real.sh robot_namespace:=robot_1
```

This starts the Go2-W and MID360 drivers only. Open the editor in the same
ROS domain and namespace:

```bash
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1
```

The **GPS navigation** tab accepts a map-frame X/Y goal via `NavigateToPose`
or a latitude/longitude/altitude goal via `gp_goal`. **LiDAR mapping** accepts
an output directory, optional old PCD, and an ENU rectangle. It starts the
mapping stack and sends an `AreaSearch` action. **Network navigation** accepts
a map directory containing `net.yaml`, chooses PCD or 2D grid localization,
and sends a `NavigateToPose` action. The **Start navigation** button starts
the selected navigation stack without a task; **Send task** also starts it if
needed. Only one navigation mode may run at a time. **Stop navigation** sends
an Action cancel request and stops the editor-owned navigation stack; the
hardware process stays up. The log pane shows launcher/task output and ROS
`/rosout` messages, including driver logs. Its node selector filters by ROS
logger name or editor command, and its level selector shows all logs or only
INFO, WARN, or ERROR; changing either selector also filters earlier messages.
The editor must remain open while
its navigation stack is active. Closing the editor also stops the navigation,
mapping, task, and save command process groups it started; a separately
launched simulator remains running.

In the LiDAR tab, **Save mapping results** calls `/<ns>/optimize_and_save_map`.
After sufficient keyframes and live grid observations, a new session directory
contains the optimized PCD, trajectory, and `map.pgm`/`map.yaml`. `net.yaml`
is drawn and saved separately in the editor.

For command-line full-stack operation use `bash launch_real.sh --full-stack
nav_mode:=...` instead of the hardware-only process.

For the `outdoor_nav_sim` HIL environment, start only its sensor/actuator
simulator (do not start a second navigation stack), then launch the editor
with the simulator's ROS environment and navigation YAML:

```bash
source /home/nhy/Go2-w_nav/outdoor_nav_sim/ros_env.sh
source /home/nhy/outdoor_nav_1111/install/local_setup.bash
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1 \
  simulation_mode:=true \
  navigation_params_file:=/home/nhy/Go2-w_nav/outdoor_nav_sim/simulation/config/nav.yaml
```

Simulation mode keeps the same task tabs and disables Go2-W/MID360 driver
startup; GPS navigation also skips MAVROS and PX4 origin setting because the
simulator publishes `mavros/odom`. FAST-LIO simulation inputs now align LiDAR
and IMU timestamps and provide the MID360 point fields expected by its
preprocessor. The simulator and editor must use the same ROS domain and DDS
implementation. After starting a LiDAR mode, confirm `/<ns>/Odometry` and the
`map -> odom -> base_link` TF chain in the operation log or ROS tools.

The SLAM side is `lio_backend/slam_occupancy_grid_node`. It projects each
FAST-LIO registered scan into a fixed 2D grid, ray traces observed free space,
and maintains occupied/free evidence. Unknown cells remain unknown until seen.
The grid is published in `map_frame`; a received `map_to_odom` correction is
applied to scans and the robot pose. For old-map updates the converter waits
for the backend correction before adding observations.

Default topics under the robot namespace:

| Topic | Type | Purpose |
|---|---|---|
| `slam/occupancy_grid` | `nav_msgs/msg/OccupancyGrid` | Live projected 2D grid |
| `map` | `nav_msgs/msg/OccupancyGrid` | Existing static 2D map, when available |
| `slam/map_pose` | `nav_msgs/msg/Odometry` | Robot pose in the grid frame |

Launch the editor in the same ROS domain as SLAM:

```bash
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1
```

Map topic, static map topic, pose topic, resolution, dimensions, map origin and
height band are ROS parameters. `slam_occupancy_grid_node` defaults to a 0.1 m
resolution, a 40 m by 40 m grid with origin at (-20 m, -20 m), and a 0.10–2.0 m obstacle height band.
When using a pre-existing map, ensure the SLAM backend receives an initial pose
and publishes `map_to_odom`; the editor intentionally waits for the resulting
map-frame observations.

The live grid is a rolling evidence projection from registered scans, not a
semantic or persistent static map. The optimized static PCD remains the map
backend's saved artifact. A new run starts with an empty live grid.
