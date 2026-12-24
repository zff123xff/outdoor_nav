# ROS 2 map editor

This package provides a Qt raster map editor with a ROS 2 bridge for live 2D
mapping data. It displays a
live `nav_msgs/msg/OccupancyGrid`, the matching robot pose, and the grid origin.
It does not render the 3D point cloud. Road topology project parsing and
node/edge editing have been removed.

## Local editor controlling a remote robot over SSH

Build `map_editor` on the computer with a display, then start it locally with
the robot namespace (for example `robot_1`). In the **连接方式** panel choose
**SSH 远端**, enter the remote host, SSH user, port, and the absolute path to
the remote `outdoor_nav_1111` project. Set **远端 ROS_DOMAIN_ID** only if the
remote ROS processes use a domain that the SSH login environment does not
already provide. Click **连接 / 验证** before starting navigation.

The remote project needs a built `install/local_setup.bash`, ROS 2 Humble,
`rclpy`, and key-based SSH access. The GUI sends its embedded telemetry script
through SSH, so the remote project does not need a rebuilt map editor. Map,
pose, and ROS logs return through that SSH session. Navigation launches,
actions, map saving, cancellation, and initial pose publication run in the
remote workspace. The robot hardware stack must already be running there. Go2-W and MID360 are
owned by the independent `outdoor-real.service` boot service. The editor always
passes `use_go2w_driver:=false` and `use_mid360:=false` when starting navigation;
its named-process stop list excludes both drivers. Starting/stopping navigation
does not start/stop that hardware service. An older running navigation launch
that included hardware must be stopped once before using this separation.
In SSH mode, the indoor navigation directory browser shows one level at a time
under the configured remote project. Double-click a folder to enter it, use
Parent or Project root to go back, and select the current directory to confirm.
SSH directory loading is asynchronous and can be cancelled; symlinks outside
the project are excluded. The PCD and layered-map selectors list matching
files in the selected remote directory. These fields store project-relative
paths (`.` means the project root), and launch resolves them against the remote
project path. Manually entered remote map paths must also be relative to that
project; paths escaping the project are rejected. Local ROS mode continues to
use absolute local paths. Selecting a remote map directory displays the corresponding PCD from the local
project at the same relative path (optimized_map.pcd, map.pcd, static_map.pcd,
or the only PCD). Selecting a PCD file also refreshes this local preview.
The local project root is located above the running editor executable; no PCD
is downloaded from the remote host. Missing local files are reported in the
operation log. Keep local and remote copies of the selected map consistent.
Navigation paths remain remote project-relative paths. PCD previews are not
traversability maps; the navigation backend decides path feasibility and
unknown-space policy.
The remote project path and navigation parameter file still refer directly to
the remote filesystem. Stop navigation before changing the SSH target. Closing the
editor stops the navigation processes it launched.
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
mapping stack and sends an `AreaSearch` action. **Indoor map navigation** accepts
a map directory containing a PCD or `map.yaml`; selecting the directory fills
the editable PCD and optional PCT `.pickle` layered-map paths. It chooses PCD or
2D grid localization,
and accepts an X/Y/Z goal (Z selects the requested traversable layer),
and sends a `NavigateToPose` action. The **Start navigation** button starts
the selected navigation stack without a task; **Send task** also starts it if
needed. Only one navigation mode may run at a time. **Stop navigation** sends
an Action cancel request and stops the editor-owned navigation stack; the
hardware process stays up. The log pane shows launcher/task output and ROS
`/rosout` messages, including driver logs. Its node selector filters by ROS
logger name or editor command, and its level selector shows all logs or only
INFO, WARN, or ERROR; changing either selector also filters earlier messages.

The map display has separate **建图画布** and **雷达导航画布** tabs. The mapping
canvas displays and initially fits the full live mapping grid; the ENU rectangle
only bounds the `AreaSearch` task and does not clip the mapping canvas. The
navigation canvas displays the static navigation map and its navigation map
topic independently.
The editor must remain open while
its navigation stack is active. Closing the editor also stops the navigation,
mapping, task, and save command process groups it started; a separately
launched simulator remains running.

Browse for the map directory to populate the PCD and `.pickle` layered-map
paths. The PCD field prefers `optimized_map.pcd`, `map.pcd`, then
`static_map.pcd`; if none exists, it uses the only `.pcd` in the directory.
A single `.pickle` file is selected automatically. Both file-path fields
remain editable, and ambiguous directories can be selected with their file
browser. Selecting a local directory also loads the discovered PCD and sibling
`map.yaml` into the local canvas when present. In SSH mode the directory and
file browsers query the remote project and keep resulting paths relative to it;
selecting remote files does not download them for local static preview.
Navigation reuses a sibling grid for planning; without `map.yaml`, startup
generates a temporary grid from the PCD for 2D planning.

For saved PCD localization, open the matching `map.yaml` grid in the editor (or
wait for its live occupancy grid), choose **Select initial position** on the
left, then press at the robot's approximate location and drag toward its
heading. The blue arrow shows the selected pose. Enter the map-frame height
in **Map initial pose**, start LiDAR mapping with an old PCD or
indoor map navigation, then click **Send initial pose** after the localization
node is ready. The editor publishes `/<robot_namespace>/initialpose` as a
`PoseWithCovarianceStamped`. New-map LiDAR mapping has no saved map to localize
against and does not require an initial pose.

In the LiDAR tab, **Enable area search** starts the automatic bounded search task. Turn it off to map with manual remote teleoperation. Ending an automatic search saves the map; **Stop navigation** ends manual mapping by saving before stopping the mapping nodes. Mapping sessions started from this editor save only `optimized_map.pcd` under a timestamped session directory. **Save mapping results** calls `/<ns>/optimize_and_save_map` immediately.
The backend's default (non-`pcd_only`) mode writes the optimized PCD, trajectory,
and `map.pgm`/`map.yaml` after sufficient keyframes and live grid observations.
PCD navigation
reuses a `map.yaml` in the selected map directory; if it is absent, startup
generates a planning grid from the optimized PCD. Live LiDAR clouds
supply local avoidance.

For command-line navigation, start hardware separately, then use
`ros2 launch robot_launch real.launch.py nav_mode:=... navigation_only:=true`.
Do not run it alongside editor-owned navigation.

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

## Select and send a map-frame navigation goal

Open a PCD with **File → Open PCD map…**, or choose one in the indoor map
navigation tab. The editor draws a top-down XY preview from ASCII, binary, or
binary-compressed PCD data. PCD coordinates are displayed directly in the
selected robot's `map` frame; the view does not apply sensor extrinsics or add
another TF frame. A sibling `map.yaml` is loaded when it exists. The PCD layer
can be toggled independently from the grid layer.

Choose **Select goal point** on the left, press at the target location, drag in
the desired heading, then release. The orange arrow and the X/Y/Z/yaw fields
show the target that will be sent. **Reselect** starts over; **Cancel pick**
clears the unsent target; **Confirm send** submits a
`nav2_msgs/action/NavigateToPose` goal to the selected namespace. Escape exits
pick mode. This action is separate from the blue initial-pose tool, which still
publishes `PoseWithCovarianceStamped` on `/<namespace>/initialpose`.

Sending is blocked unless the editor has a map, a fresh `map → base_link` TF
exists in the selected robot's map frame, the `NavigateToPose`,
`compute_path_to_pose`, and `follow_path` actions are available, and the active
localization node reports the same map file currently shown in the editor. A
fresh global costmap, when available, provides only a hard-collision and
map-boundary precheck (including frame and data validity). Unknown cells and
soft inflation are not rejected by the editor. Missing/stale costmap previews
and static/live display grids do not block submission. The planner owns
allow_unknown, goal tolerance and reachability; the controller owns physical
collision protection. The editor never silently moves a goal. Once a goal is
accepted, a new goal may be submitted; NetNavigator preempts the old mission.
Old CLI feedback cannot overwrite the latest request's status.

Build the focused mouse/coordinate and payload checks with:

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
colcon build --packages-select map_editor --symlink-install --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/map_editor --output-on-failure
```
