# FAST-LIO backend

This ROS 2 node adapts the source project's `laser_slam_3d` backend algorithm
to FAST-LIO's available topics. It pairs relative `Odometry` with
`cloud_registered_body` by exact timestamp, selects keyframes by travel or
rotation, proposes loop closures by keyframe separation and XY distance,
validates them with NDT, and optimizes relative poses with a Ceres pose graph.
The first vertex is fixed. Ceres replaces source G2O because the source only
bundles x86_64 G2O binaries, which cannot be deployed on the NX ARM target.
It does not import the source package's frontend, GPS, or G2O binaries.

## Mapping

Run with `mode:=mapping output_dir:=/path/to/map_sessions`. Leave `map_path`
empty to start a new map. To continue an existing map, set `map_path` to its
PCD, wait for raw odometry, and publish `initialpose` in the saved map frame.
The backend registers new scans against the old map plus accepted new
keyframes, so the registration target can extend beyond the old coverage.
It keeps the old map fixed, optimizes the new keyframe trajectory,
and writes a filtered static PCD to a new map version. If a supplied map cannot
be loaded, mapping startup fails; it never silently starts a new map.

Call
`/<ns>/optimize_and_save_map` (`std_srvs/srv/Trigger`) after exploration or
when a map checkpoint is wanted. Each successful call creates a new
`map_<timestamp>/` directory with `optimized_map.pcd`,
`optimized_poses.txt`, `map.pgm`, `map.yaml`, and `metadata.txt` when launched
through `slam.launch.py` in mapping mode. The service requires an observed
`slam/occupancy_grid` in the same map frame and exports occupied, free, and
unknown cells using ROS map-server trinary conventions. It reports the saved path
and loop count. A map with zero loop edges is a keyframe map with no loop
correction; it is still saved. Raw FAST-LIO odometry remains continuous.
An existing `metadata.txt` must name the configured `map_frame`; external
PCDs without metadata rely on the supplied `map_frame` and `initialpose`.

### Static PCD filtering

The old PCD is the static prior. At save time, the optimized keyframe poses
place each deskewed body scan in the map frame. For each ray, its endpoint is
occupied evidence and sampled voxels before the endpoint are free evidence.
Evidence is counted once per keyframe per voxel. New voxels need at least
`static_min_hit_frames` occupied keyframes (default 3) and twice as many hits
as free observations. An old voxel is cleared from the **new version only**
after `old_clear_min_free_frames` free keyframes (default 5), more than twice
as many free as hit observations, and no repeatedly observed hit in adjacent
voxels. The endpoint margin prevents a ray from clearing its own surface.
`ray_max_length` defaults to 30 m. Set `sensor_origin_in_body` to the calibrated
LiDAR origin expressed in the body cloud frame; its default is `[0,0,0]`.
The saved `metadata.txt` records static, cleared, added, and excluded voxel
counts. The registration target may contain provisional new scans, but the
saved PCD contains only confirmed static voxels. This is a conservative
visibility filter, not semantic object classification; it needs multiple
well-registered viewpoints and should be tuned on sensor data.

## Localization in a saved map

Run with `mode:=localization map_path:=/path/to/optimized_map.pcd`.
Publish `/<ns>/initialpose` in `map_frame` after the raw odometry stream is
live. The node uses this as the NDT seed, refines each deskewed body scan
against the loaded PCD, then publishes `/<ns>/localized_odom` (map-frame body
pose) and `/<ns>/map_to_odom` (`TransformStamped` data topic). It publishes
**no TF**; the navigation adapter must own the dynamic TF. The
`localization_radius` parameter limits each NDT target to a cube around the
predicted pose (default 20 m half-width). The `max_fitness`,
`max_alignment_translation`, and `max_alignment_angle` parameters reject
poor or implausibly large NDT corrections. The `/<ns>/backend_status` topic reports `waiting_map`, `waiting_initialpose`,
`localized`, or `localization_rejected`. `/<ns>/reload_map` reloads the configured
`map_path` and requires a fresh `initialpose`.

The PCD and `initialpose` must refer to the same mapping coordinate system.
Input `Odometry.child_frame_id` and cloud frame must match. Default input
topics are relative to the robot namespace, and frame names still need the
external robot-frame adapter. The node requires Ceres and PCL development packages.

The backend-only entry point is `ros2 launch lio_backend backend.launch.py`.
`ros2 launch lio_backend slam.launch.py robot_namespace:=robot_1
mode:=mapping output_dir:=/maps/sessions` starts FAST-LIO and the backend
together, consuming an already-running namespaced MID360 driver. For an old
map, also pass `map_path:=/maps/site/optimized_map.pcd` and publish
`/robot_1/initialpose`. For localization, use `mode:=localization` and
`map_path`. This launch starts no robot motion and publishes no TF.
The system `lidar_mapping` launch now composes FAST-LIO, the backend,
`nav2_input_bridge` (`Odometry` to `odom -> base_link` TF), a map correction
TF adapter, Nav2 FollowPath, and the co-search AreaSearch action. Co-search
relays FAST-LIO odometry to reliable `/<ns>/odom` for Nav2 and its native
engine. The `network_nav`
road planner and executor remain gated. Hardware sensor-frame alignment still
needs validation before motion is requested.

The isolated synthetic ROS integration check is in
`tests/check_lio_backend_runtime.py`. It loads an old PCD, accepts an
`initialpose`, localizes repeated deskewed scans, and verifies that a removed
old obstacle disappears, a stable new feature remains, and a one-frame
obstacle is excluded from the new PCD.

## Live 2D grid for map_editor

`slam.launch.py` also starts `slam_occupancy_grid_node`. It subscribes to
FAST-LIO `cloud_registered` and `Odometry`, ray traces visible scan returns,
and publishes `slam/occupancy_grid` plus `slam/map_pose` in the robot namespace.
For a supplied old map it waits for `map_to_odom` before adding any cells. The
grid is a live 2D projection for visualization and route editing; map editor
does not consume or display the PCD directly. Its defaults are configurable
with `resolution`, `width`, `height`, `origin_x`, `origin_y`, `z_min`, and
`z_max` parameters on `slam_occupancy_grid`.

The exported grid is the latest live ray-traced observation. It does not
reproject historical scans after the backend's final pose-graph optimization,
so loop closure can leave an offset relative to `optimized_map.pcd`. Areas of
an old PCD that were not scanned in this run remain unknown in the grid. The
grid extent is fixed by launch arguments; configure it to cover the expected
exploration area before mapping.
