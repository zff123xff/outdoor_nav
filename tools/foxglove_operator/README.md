# Unified Outdoor Nav Studio — integration candidate

One manager: src/outdoor_operator. One extension: tools/foxglove_operator.
The localization/TEB branch is the baseline; the current slam MAVROS changes
are merged. The React editor, road graph and typed service design were
adapted from feature/foxglove-operator-studio. The original branches remain
unchanged. This branch is NOT a validated production release.

## Robot-side first test (physical motion disabled)

Stop any older navigation-owned Foxglove bridge and manager. Keep exactly
one independently launched hardware stack. Do not run Qt Map Editor and
the operator manager as simultaneous navigation owners.

```bash
cd ~/ww/outdoor_nav_1111
source /opt/ros/humble/setup.bash
source ~/ww/3rd/unitree_ros2/cyclonedds_ws/install/local_setup.bash
source install/setup.bash
# Check apt's planned changes; do not upgrade ROS libraries blindly.
sudo apt install ros-humble-foxglove-bridge python3-numpy python3-yaml python3-pil
python3 -m compileall -q src/outdoor_operator/scripts src/outdoor_operator/launch
python3 -m unittest discover -s src/outdoor_operator/test
colcon build --packages-select outdoor_operator robot_launch map_editor --parallel-workers 8 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export GO2W_NET_IFACE=enxc8a362614784
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ./setup_go2w.sh
ros2 launch outdoor_operator operator.launch.py robot_namespace:=robot_1
```

Default control, motion and map-write permissions are false. This is not a
physical motor-disable or an E-stop. The hardware service must use the same
single-interface DDS configuration; updating its config does not modify
already running processes. Stop movement before any hardware restart.
Use the existing hardware boot service to start Go2-W, MID360 and MAVROS
exactly once. Navigation launches have use_mavros, use_go2w_driver,
use_mid360 and use_foxglove disabled; GPS mode still sets PX4 origin through
the existing MAVROS. No hardware auto-restart is performed by this change.

## Workstation

```bash
cd tools/foxglove_operator
npm install
npm run typecheck
npm run build
npm run local-install
ssh -N -L 8765:127.0.0.1:8765 nhy@192.168.81.193
```

Open Foxglove, connect to ws://127.0.0.1:8765, import layouts/robot_1.json
(optional starter layout) and add Outdoor Nav Studio. The example IP is
the known Wi-Fi address; verify it. Build/installation needs a supported
Node.js and Foxglove extension account/version. There is no prebuilt .foxe
or verified package lock in this integration candidate.

## API and map contract

16 typed services under /robot_1/manager/*, generated in outdoor_operator
(not the task_interfaces package). No arbitrary shell or client cmd_vel
publication. Actions and permissions are checked on the robot.
Request acceptance is not task completion: consult /robot_1/manager/status.
Initial pose requires the selected running map identity and backend readiness.
Goals require fresh localization and action servers. Known hard collisions
veto a goal; unknown/soft costs remain existing planner policy.
Manual stop/cancellation does not replace physical emergency stop.

The map browser starts at the robot workspace itself, shows child directories and supported map files, and is shared by navigation, mapping and editors. No pre-existing map/ directory is required. An explicit map_root launch argument may optionally narrow browsing to an existing project subdirectory. Paths remain project-relative; hidden paths, traversal and symlinks are rejected. Stop any older manager before upgrading because the per-robot lock now lives at the workspace root. Grid editor
requires trinary map.yaml and opaque 8-bit grayscale image <=1M cells.
Raster/mask/road revision is verified and a sibling bundle is saved via
Linux RENAME_NOREPLACE; existing directories must survive duplicate-name
errors. Keepout is also baked into occupied cells; clearing its mask alone
does not free an already occupied cell. PCD is copied only when origin is
unchanged. A transformed raster becomes a grid-only bundle; tomograms are
never copied to an edited bundle. Road graphs are stored and validated but
not yet used by the global planner. PCD-only bundles need an offline grid
generated with existing pcd_to_grid before raster editing. Native 3D road editing is described below; binary_compressed PCD preview is not supported.

## Telemetry

Use telemetry/map, telemetry/mapping_grid, telemetry/odom,
telemetry/cmd_vel, telemetry/global_path, telemetry/teb_local_plan,
telemetry/teb_global_plan, telemetry/teb_candidate_plan,
telemetry/teb_markers, telemetry/local_costmap, telemetry/global_costmap,
operator/live_cloud and operator/preview_cloud in the robot namespace.
Cloud 2 Hz/10k points, paths 5 Hz, costmaps 2 Hz, odom and velocity 10 Hz.
Raw heavy topics are not in the operator's WebSocket allowlist. Live
relays publish new samples only; static previews are intentionally latched.
QoS/actual topic types and rendering behavior must be checked on the robot.

## Live incremental mapping

Use the **实时建图** tab during lidar_mapping. It displays complete replacement
snapshots from `/<namespace>/slam/mapping_cloud` in the map frame (not an
accumulation of raw scans in the frontend). The old static preview is not
visible in this tab, so cleared voxels are not drawn again by an overlay.
Enable the optional live scan layer only to inspect current returns.
The static preview/initial pose tools remain in the map and path tab.

The mapping backend replays accepted keyframes at low cadence in a separate
worker using the same multi-keyframe hit/free policy as the saved PCD.
New static points require confirmation, so early scans can be absent from
the static preview. Five qualifying distinct free keyframes are required by
the default policy to clear an old voxel, with free votes strictly greater
than twice its hit votes. Neighbor hits no longer veto removal. Unseen or
occluded cells are kept; `removed_old_near_hits` counts removals that the old
neighborhood rule would have blocked.
The publish limit is 50,000 points, not a map storage limit. A slow replay
reduces preview update frequency; it does not queue more replay work.
Rebuild lio_backend and outdoor_operator, restart operator (not hardware),
and reimport the starter layout. Do not enable normal robot motion before
replay and target-device load validation.

## Live ROS logs

Both starter layouts include a **运行日志** (Live logs) tab using the
extension's dedicated `runtime-logs` panel on the global `/rosout` topic.
Use the top-row node/logger and exact severity dropdowns together with the
keyword field (for example, `TEB_STAGE_PERF` or `FAST_LIO_SCHED`).
The dropdowns are populated from the most recent 1,500 received logs;
filters do not change the ROS subscription or publication level.
The auto-scroll checkbox can be disabled to inspect older retained logs.
The individual manager status and manager/log panels remain separate.

After pulling the update, run `npm run build` and `npm run local-install`
in this directory, restart Foxglove and reimport `layouts/robot_1.json`.
To keep an existing customized layout, replace the native Log panel in
its Live logs tab with the extension panel `runtime-logs` instead.
The bridge already allows `/rosout`; no robot-side rebuild or restart is
needed. The global topic may include other robot namespaces.
The panel displays live ROS logs, not historical journal files or arbitrary
process stdout/stderr. Selecting DEBUG does not enable DEBUG publication.

## Optional boot integration (after read-only acceptance)

A separate outdoor-operator.service is provided; it is NOT auto-enabled
by this branch. For the known nhy installation, after reviewing robot.env
and confirming the existing hardware service is healthy:

```bash
sudo install -m 644 deploy/nx/autostart/outdoor-operator.service /etc/systemd/system/outdoor-operator.service
sudo systemctl daemon-reload
sudo systemctl start outdoor-operator.service
# Enable at boot only after validation:
# sudo systemctl enable outdoor-operator.service
```

Do not run a manually launched operator alongside that service.
The service uses robot.env OPERATOR_ALLOW_* flags (all false by default).
Do not enable movement merely to test the UI. Once read-only tests pass,
test management and map writes with motion physically disabled and
allow_control:=true allow_map_write:=true allow_motion:=false. Verify
cancel during pending Action, rejected goal, save failure, existing map
collision and duplicate stack. Then validate physical motion only under
supervision with independent stop available.

Measure velocity_publish, control loop duration, missed cycles, snapshot
expiration and odom age with no client, paths-only and live-cloud views.
Do not merge to the production branch until ROS/TypeScript compilation,
service contract, layout, HIL/robot and load tests pass.


## Static PCD and 3D draft selection

Select a PCD map directory or PCD file to load a static preview asynchronously; PCD preview and road editing are independent of running navigation and localization. Only one preview is cached; selecting another map invalidates the prior preview when loading begins. The preview adds a visualization-only `robot_1/operator_preview` child of `robot_1/map`; it does NOT publish `map -> odom`. In 3D choose `robot_1/operator_preview` as Fixed and Display frame (first reference node and ENU axes for GPS-road and LiDAR PCD preview when references exist; identical to map when no reference exists), and enable `/robot_1/operator/preview_cloud`. The native 3D Publish tools must use `/robot_1/operator/pick_initialpose` (2D pose estimate) and `/robot_1/operator/pick_goal` (2D pose). These two client publish topics are exclusively navigation pose drafts; the independent road point topic is described below. They relay validated map-frame pose drafts to the control panel, never to Nav2 or localization directly. Check Z manually, confirm the coordinates and click Send. `allow_motion:=false` still permits initial pose with `allow_control:=true`. No native 3D publish directly to `/initialpose`, `/goal_pose`, or `/cmd_vel` is authorized. Rebuild both the operator ROS package and extension and reimport the updated layout. Binary and ASCII PCD remain supported; binary_compressed is not supported by the preview reader.

## Front camera video

The hardware launcher starts the RTSP receiver and demand-driven JPEG preview
by default; disable with `use_rtsp_camera:=false` or disable only the preview
with `use_camera_preview:=false`. Both starter layouts include a **前视视频**
tab using the native Image panel and
`/robot_1/front_camera/preview/compressed`. For a different namespace select
its corresponding topic in the Image panel. Existing customized layouts
can add the native Image panel manually; no extension rebuild is required.
Rebuild rtsp_camera_ros2, robot_launch and outdoor_operator, stop motion and
restart the existing hardware and operator services (do not launch duplicates).
Only compressed preview is whitelisted; no raw image traffic over WebSocket.


## Native 3D road network editing (net.yaml)

- Use the existing map/path 3D panel, Fixed and Display frame `robot_1/map`.
  Select a map directory or PCD in the Road tab and click Preview PCD.
  `operator/preview_cloud` and `operator/road_network` show the cloud and
  the route for the same directory. Missing net.yaml starts an empty draft;
  malformed road files report an error without hiding the PCD.
- **Select:** use the native 3D Select tool and click a road node, label or
  line directly. Under the road MarkerArray topic settings set Selection
  variable to road_selected_id (included in the starter layout). The default
  selected_id is also supported for existing layouts. The Road tab shows the
  received ID and selection result. Road marker IDs are distinct and stable
  across draft changes. If no object is picked, hide the PCD temporarily or
  use the 2D point tool for coordinate-based picking in Select/Connect mode.
  Markers are drawn 0.25 m above their stored positions for visibility. Edge
  rendering ends 0.55 m short of each node (less for short edges), so clicking
  a node does not also pick all incident edges. The graph topology, actual
  edge endpoints and saved Z are unchanged. Crossing lines may still produce
  the native multi-object selection menu.
- **Add:** use Publish → 2D point on
  `/robot_1/operator/pick_road_node` (configured in the starter layout).
  **Connect:** switch to native Select, click the start and end nodes. A
  newly added or previously selected node is retained as the start; click
  Cancel selection to choose a different start. New and existing nodes
  share one graph. **Move:** select a node, then publish its new location.
  The two delete buttons remove a matching selection immediately; if nothing
  of that type is selected, they enter a delete mode. Click the object using
  Select, or publish a nearby 2D point for type-specific coordinate picking.
  Click the active delete button again to exit. Deleting a node removes its
  incident edges; deleting an edge preserves both endpoint nodes. Undo
  restores the last edit.
  New nodes have z=0; existing Z and unknown reference columns are preserved.
  No direction is inferred.
- Save writes only net.yaml in the selected draft's map directory; it
  requires existing allow_map_write, not allow_motion/control, idle navigation,
  odometry, or dynamic TF. SaveRoadNetwork's legacy graph_json/revision
  fields are retained for wire compatibility but the backend draft is
  authoritative (send empty graph_json and revision). External changes to
  saved road contents require reloading, not a timestamp check. No planner consumes this draft yet. Switching maps requires
  saving or explicitly discarding unsaved changes.
- Existing road_network.json may be imported as topology when net.yaml does
  not exist. Legacy arbitrary string IDs are mapped to integers; direction,
  width, speed and other legacy attributes are not representable in the
  reference format and are not inferred/copied into net.yaml. The original
  JSON file is left untouched; net.yaml takes precedence after save.
- Static road markers and editor state are published on change with
  transient-local QoS. Adding/moving uses a 2D map plane, not point-cloud
  surface raycasting. Selecting uses native marker identity. Initial pose and goal tools remain separate.
- Rebuild outdoor_operator and the extension, restart operator (not hardware),
  and import layouts/robot_1.json. For customized layouts manually enable the
  road MarkerArray and configure the 2D point publish topic. Check picking and
  late subscriptions on the installed Foxglove version before relying on it.

## GPS favorite points

In GPS Navigation mode, the GPS point management browser is always visible.
Browse project directories, create an empty folder, then explicitly create
one or more individually named JSON files in it. Existing gps_points.json
files are still selectable without migration. Each named file uses the same format:

```json
{
  "version": 1,
  "points": [
    {
      "id": "stable-point-id",
      "latitude": 30.1234567,
      "longitude": 120.1234567,
      "altitude": 12.5,
      "note": "测试位置 A"
    }
  ]
}
```

Choose New point, enter latitude/longitude/altitude and a note, then Save new
point. Selecting an existing item fills the same fields; Save modification
updates that point and Delete point removes it. Each CRUD operation writes
the file immediately and atomically; the original navigation goal is not
sent. The extension sends remarks through the GpsPoints service as ASCII
JSON in note_json (and folder/file paths in path_json) to avoid multibyte string truncation; the backend decodes
it before saving plain Unicode JSON and publishing marker text. Direct ROS
service clients may still use note when note_json is empty. Loading and selecting need neither localization nor navigation nor
motion/control permissions. Creating a folder and point edits require
`allow_map_write:=true`, but do not require navigation to stop.

The map/path 3D panel displays `/robot_1/operator/gps_points` as green
spheres and note labels. Set this topic's Selection variable to
`gps_selected_id` (included in the provided layout). Select a marker or
label to fill the same GPS target fields; the default `selected_id` also
works when the topic is enabled in an existing layout. Select in the
dropdown if native object picking is ambiguous. Clicking a point only edits the point; navigation is initiated in the separate
Task execution panel. Choose Single point (140), Two-point round-trip
patrol (141), or Ordered multi-point (145). Select points from JSON files or
add manual LLA points; reorder/delete before confirming. Task 141 requires
exactly two points and performs one round trip starting at the nearest
endpoint. Task 145 traverses the list in order and stops on failure.

The manager's send_gps_task service is only the Operator RPC facade. After
permission, localization and projection checks it publishes the original
task_interfaces/msg/Task on /<namespace>/task (float32 LLA triplets).
The old send_gps_goal service also publishes task 140. No separate gps_task
Action is started; all GPS tasks share the public dispatcher. Operator uses
robot_task_status and task_feedback with the mission_seq_id to track its
request, and cancels by publishing Task with cancel=true, task type and
sequence. Use the same version of outdoor_operator and task_pipeline;
reinstall the extension and restart Operator/navigation. No hardware restart
is required solely for this change.

File coordinates are LLA, not ENU. With no navigation running, visualization
uses the nav2_input_bridge reference from the configured `params_file` or
the same installed robot_launch/config/go2w_nav2.yaml selected by real.launch.
While GPS navigation is running, the adapter asynchronously reads the active
nav2_input_bridge reference and frame and refreshes markers if it changes.
Both goal submission and visualization use the existing
multi_goal_to_gp_goal.coordinates.lla_to_enu projection. If no reference is
available or a non-GPS navigation mode is running, the point list remains
editable but no geographically misleading markers are drawn. No timestamps,
odometry or TF freshness checks are added to file editing.

## 激光与飞控速度（GPS 辅助融合）

Both shipped layouts have a **激光与飞控速度** tab with three native Plot
panels (forward X, left Y, up Z, all m/s), and a raw bridge-status panel.
Each plot compares:
- green: `lio_velocity/raw_base` (scan posterior, at the original base_link origin),
- blue: `lio_velocity/propagated_base` (IMU propagation, pre-fusion gate),
- amber: `mavros/odom` (Pixhawk EKF2 reported body-frame velocity).

The two new TwistStamped streams apply the shared MID360 mount and lever arm,
retain the original posterior/propagated IMU observation stamps, and require
neither GPS heading alignment nor FCU streaming. They are diagnostics published
only when subscribed (best-effort sensor QoS); they do not change navigation
or FCU inputs. PX4's
reported velocity reference point and physical mounting alignment must be
verified before interpreting small differences (especially during rotation).
All plots are configured for ROS header timestamps, not WebSocket receive
time. Missing traces are not zero velocity. The status panel indicates bridge
readiness/streaming, not proof that EKF2 accepted external velocity.

Rebuild `fast_lio`, `robot_launch`, `outdoor_operator` and `nav_coordination`,
restart the hardware service and Operator. The auxiliary LIO is hardware-owned
and runs across GPS, radar and idle modes. The plotted topics are unchanged;
the existing layout remains functional. Reimport `layouts/robot_1.json` only
to update the legend labels. The plots show the auxiliary LIO, not the independent
navigation LIO. No extension rebuild or new WebSocket channels are needed.
The new channels are read-only via WebSocket.

### One layout for point-to-point connections

Install the updated extension and import `layouts/auto.json` once. The custom panel determines the target from the **unique** advertised `/<namespace>/manager/status` topic and immediately clears the old local drafts, status and confirmations when it changes. With zero or multiple manager namespaces, no control service is called. The extension also provides stable, read-only visualization aliases `/outdoor_nav/view/...` for native panels (point cloud, images, charts, Raw Messages, etc.); these are Foxglove-side aliases, not extra ROS publishers.

Native 3D panels in the auto layout have no hard-coded frame and initially let Foxglove select an available TF frame. The actual TF tree is not renamed. Check/select the actual robot's `<namespace>/map` or `<namespace>/operator_preview` when needed (especially for static map preview, or if a saved frame becomes stale after reconnecting). The native 3D draft tools use fixed `/outdoor_nav/input/pick_*` topics remapped by the updated robot-side Bridge to its own namespaced draft inputs; the manager's actual frame validation and movement confirmation are unchanged. No direct navigation or velocity command is published by this alias mechanism.

Update and rebuild `outdoor_operator` on the robot and restart only Operator for the stable draft inputs. Install/build the extension on the Foxglove host and import `auto.json`. The robot-specific layouts and generator remain available if a specific fixed/preview frame is preferred.
