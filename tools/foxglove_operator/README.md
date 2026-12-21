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

15 typed services under /robot_1/manager/*, generated in outdoor_operator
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
generated with existing pcd_to_grid before raster editing. Direct 3D
editing and binary_compressed PCD preview are not supported.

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

The starter layout includes a **运行日志** (Live logs) tab using the native
Foxglove Log panel on the global `/rosout` topic. It defaults to INFO and
above, with no text filter. Use the panel settings to select node/logger
names and minimum severity (including DEBUG), and use the search box for
message tags such as `TEB_STAGE_PERF` or `FAST_LIO_SCHED`.
The bridge already allows `/rosout`; no new topics, services or changes to
robot permissions are needed. ROS logs from other namespaces may appear
as well; select the relevant names in the panel settings. The individual
manager status and manager/log raw-message panels remain separate.

Pull the updated layout on the workstation and import
`layouts/robot_1.json` again, or add a native Log panel to an existing
customized layout and set its topic to `/rosout`. This layout-only change
requires no extension rebuild or robot-side restart. The panel shows live
ROS log messages received through the connection, not historical journal
files, arbitrary process stdout/stderr or launch exceptions which were not
published to ROS. Lowering the display threshold does not enable DEBUG
publication on the robot.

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

Select a PCD map directory or PCD file to load a static preview asynchronously; the same active PCD can be previewed while navigation is waiting for initial pose or running. Only one preview is cached; selecting another map invalidates the prior preview when loading begins. The preview adds a visualization-only `robot_1/operator_preview` child of `robot_1/map`; it does NOT publish `map -> odom`. In 3D choose `robot_1/map` as Fixed and Display frame, and enable `/robot_1/operator/preview_cloud`. The native 3D Publish tools must use `/robot_1/operator/pick_initialpose` (2D pose estimate) and `/robot_1/operator/pick_goal` (2D pose). Only these two client publish topics are whitelisted. They relay validated map-frame pose drafts to the control panel, never to Nav2 or localization directly. Check Z manually, confirm the coordinates and click Send. `allow_motion:=false` still permits initial pose with `allow_control:=true`. No native 3D publish directly to `/initialpose`, `/goal_pose`, or `/cmd_vel` is authorized. Rebuild both the operator ROS package and extension and reimport the updated layout. Binary and ASCII PCD remain supported; binary_compressed is not supported by the preview reader.
