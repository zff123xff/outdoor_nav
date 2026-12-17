# Outdoor Navigation Operator (Foxglove migration preview)

This directory is the workstation extension. The ROS package is
`src/outdoor_operator`. This is a development preview; do not enable
motion on a physical robot before the safety/functional acceptance checks.

## 1. Robot build and read-only launch

Keep the independent hardware service running once. Stop any old
navigation launch with Foxglove enabled before starting this server.
Install the Foxglove bridge through apt if absent; no need to rebuild Nav2.

```bash
cd ~/ww/outdoor_nav_1111
source install/setup.bash
colcon build --packages-select outdoor_operator robot_launch --parallel-workers 8
source install/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/nhy/cyclonedds-wired.xml
ros2 launch outdoor_operator operator.launch.py robot_namespace:=robot_1
```

Default: control, motion and map writes are disabled. Only one bridge
listens at 127.0.0.1:8765. The manager owns no hardware process. If a
manually started navigation stack already exists, it remains external;
the manager refuses to launch a second stack. Manual launch must use
use_foxglove:=false. If needed install ordinary OS Python packages
python3-numpy, python3-yaml, python3-pil; do not upgrade ROS dependencies
without checking ABI.

From the workstation:
```bash
ssh -N -L 8765:127.0.0.1:8765 nhy@192.168.81.193
```
Open Foxglove WebSocket ws://127.0.0.1:8765.

## 2. Build workstation extension

Node.js 20+ and npm required. The pinned extension tooling follows the
official create-foxglove-extension template. Generate a lockfile on the
first successful install; do not commit node_modules.

```bash
cd tools/foxglove_operator
npm install
npm run typecheck
npm run build
npm run local-install
# or npm run package, then install the generated .foxe
```

Restart Foxglove if needed and add the Outdoor Navigation Operator
custom panel. Local extension installation may depend on Foxglove account
permissions/developer-seat policy. The repository does not contain a
precompiled .foxe. A native-panel starter layout is provided as
layouts/robot_1.json; import it, then add the custom operator panel. Its
compatibility has not been verified against the installed desktop version.

Recommended layout: custom operator panel on the left, native 3D on the
right (fixed frame robot_1/map), native Plot and Log below. Enable
/robot_1/operator/preview_cloud (static map; request while idle),
/robot_1/operator/live_cloud (2 Hz, max 10k XYZ points), /robot_1/map,
 /robot_1/slam/occupancy_grid, /tf, /tf_static, global_path,
teb_local_plan, teb_candidate_plan, teb_markers and local_costmap/costmap.
Plot /robot_1/cmd_vel.linear.x and .angular.z. The robot_1/map TF is not
expected before localization. A saved PCD preview itself can be viewed
in that frame before localization.

## 3. Map and task behavior

The operator uses one allowlisted ROS service /robot_1/operator/command.
No raw shell, no cmd_vel publisher, no Foxglove client topic publishing,
no arbitrary ROS services or parameters. Only trusted SSH users should
be given tunnel access. Control policy is configured on the robot;
the panel cannot enable it remotely.

- list_maps/load_grid: read saved immediate map-root children, trinary
  map.yaml only, max 1M cells.
- preview_pcd: binary or ASCII PCD, XYZ-only bounded preview, idle only.
  The backend's binary PCD output is supported; compressed PCD needs
  conversion. PCD-only maps can be viewed in 3D; raster editing requires
  map.yaml (generate a grid offline with the existing pcd_to_grid tool).
- start/stop: use existing real.launch.py modes; disable hardware and
  embedded Foxglove launch. Manager never adopts/kills an external stack.
- initialpose: existing-map check through active node's get_parameters,
  then publish the existing covariance message. Wait for fresh localization.
- goal: existing NavigateToPose client, fresh readiness/TF, Action
  readiness, map identity, fresh costmap hard-cell veto. Unknown/soft
  costs remain the planner's policy.
- gps_goal: active nav2_input_bridge reference read, existing ENU
  projection (5 km bound), existing NavigateToPose with correlated feedback.
- area_search: existing ENU AreaSearch Action; manual mapping is supported
  by launching with area_search disabled and using the existing physical remote.
- cancel: cancel only the manager-owned Action; do not infer arrival from
  RPC acceptance. Observe task_state and progress in operator/status.
- save_map: call existing optimize_and_save_map Trigger. Stop mapping
  normally requests save after task cancellation and terminal result.
  Save failure leaves mapping running. The explicit discard stop is not
  an emergency stop. Physical E-stop/watchdog remains independent.
- save_grid: new version only, no original map overwrite, source
  revision checked; keepout baked into new 2D occupancy map and exported
  separately. Copy binary/ASCII PCD if available. Do not use a 3D tomogram
  with the edited grid expecting keepout to apply in 3D. Tomogram editing
  and polygon/road topology are not implemented. The source grid and
  map origin/rotation are preserved. Existing keepout occupancy remains
  lethal; removing it requires explicit reviewed raster editing.

The custom canvas supports free/occupied/unknown and keepout brushes,
undo, reload, map-frame click/drag to select pose and heading, manual
Z and numeric coordinates, explicit confirmation before sending.
3D/Plot/Log remain native Foxglove panels.

## 4. Controlled acceptance testing (do not skip)

Pure map tests:
```bash
python3 -m unittest discover -s src/outdoor_operator/test
```

With physical movement disabled, use the default launch and verify status,
map listing, preview, live cloud and service whitelist. Verify unauthorized
start/goal/save_grid requests are denied. Test navigation running
externally while the manager is read-only.

Only after reviewing results, stop external navigation and restart the
operator with allow_control:=true and allow_map_write:=true while keeping
allow_motion:=false. Test start/stop, initial pose, map version export and
duplicate-stack rejection. The physical motion-disable condition must
be independent; allow_motion only blocks RPC movement requests, not
external task producers or hardware remote commands.

Before enabling allow_motion:=true, validate cancellation/terminal
status, failure paths, hardware watchdog, real QoS, and all three mode
launches in simulation or a motion-disabled test. Then supervised
low-speed testing in a clear area, with physical stop available.
Compare controller velocity_publish, missed cycles, snapshot expiration,
odom age with no Foxglove client, paths-only and live cloud. A manager
crash or communication loss does not replace a hardware E-stop.
If an unresolved request remains, stop the owned launch, confirm hardware
stopped, then restart manager. No automatic reconnect/resend of goals.

Known limitations: ROS/Humble compilation, extension build and
runtime on the target robot must be verified. No boot-service change,
no automatic replacement of Qt map_editor, starter layout not desktop-validated,
no road network editor or 3D keepout enforcement.
