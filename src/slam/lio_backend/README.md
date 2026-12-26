# FAST-LIO backend

This ROS 2 node adapts the source project's `laser_slam_3d` backend algorithm
to FAST-LIO's available topics. It pairs `odom -> imu_link` `Odometry` with
`cloud_registered_body` (`imu_link`) by exact timestamp, selects keyframes by travel or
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
Set `pcd_only:=true` to skip the grid requirement and write only
`optimized_map.pcd` in the session directory; the map editor uses this option.
An existing `metadata.txt` must identify the semantic `map` frame; a stored
runtime namespace prefix is accepted. External PCDs without metadata rely on
the supplied `map_frame` and `initialpose` and require deliberate validation.

For a new map, the first paired FAST-LIO odometry/cloud sample is held until
the static sensor transforms are available. The backend computes `T_map_odom`
from the first `T_odom_base` so the initial `base_link` origin becomes the map
origin, map Z remains aligned with odometry/gravity Z, and map X points along
the initial base forward direction projected onto the horizontal plane:

```text
R_map_odom = Rz(-yaw_initial)
t_map_odom = -R_map_odom * p_odom_base_initial
```

FAST-LIO's odometry and point clouds remain in their original odom/IMU
convention. The first graph vertex and saved keyframe poses use the resulting
map-frame IMU pose. New-map metadata records
`map_convention gravity_aligned_base_origin_v1` and
`coordinate_datum base_link_at_mapping_start`. Existing maps keep their stored
coordinates; the loader never applies a compensating rotation or translation.
FAST-LIO LiDAR profiles contain sensor/preprocessing settings only; their
embedded `extrinsic_T/R` and estimation switches are removed. The active launch
must obtain both transforms from the shared mount configuration, and direct
startup without those generated parameters fails fast.

### Static PCD filtering

See [the backend pipeline audit and measurement guide](../../../../../docs/lio_backend_resolution.md).
Both launch files accept `backend_config:=/absolute/path/to/params.yaml`.
The default is `config/backend.yaml`. The separate `config/backend_nx_test.yaml`
is an experiment with timing enabled. The save service uses a snapshot of
the selected keyframes and live grid. Later scans belong to the next save.

The old PCD is the static prior. At save time, the optimized keyframe poses
place each stored IMU-frame scan in the map frame. All stored endpoints provide
hit evidence. A separately sampled subset supplies free-space rays.
Retained geometry is reprojected again into independent output bins.
Evidence is counted once per keyframe per voxel. New voxels need at least
`static_min_hit_frames` occupied keyframes (default 3) and twice as many hits
as free observations. An old voxel is cleared from the **new version only**
after `old_clear_min_free_frames` free keyframes (default 5), more than twice
as many free as hit observations, and no repeatedly observed hit in adjacent
voxels. The endpoint margin prevents a ray from clearing its own surface.
`ray_max_length` defaults to 30 m. The LiDAR ray origin comes from the shared
`base_link -> livox_frame -> imu_link` static TF chain; the backend has no
separate sensor-origin calibration.
The saved `metadata.txt` records static, cleared, added, and excluded voxel
counts. The registration target may contain provisional new scans, but the
saved PCD contains only confirmed static voxels. This is a conservative
visibility filter, not semantic object classification; it needs multiple
well-registered viewpoints and should be tuned on sensor data.

## Localization in a saved map

Run with `mode:=localization map_path:=/path/to/optimized_map.pcd`.
Publish `/<ns>/initialpose` in `map_frame` after the raw odometry stream is
live. The initial pose keeps its `base_link` meaning. NDT uses the deskewed
`imu_link` scan directly against the PCD in `map`; candidate search positions
and correction limits remain defined at `base_link`. The backend publishes
`/<ns>/map_to_odom` (`TransformStamped` data topic), and the navigation adapter
is the only TF publisher for that edge. FAST-LIO publishes no TF, and this
backend publishes no TF. The
`localization_radius` parameter limits each NDT target to a cube around the
predicted pose (default 20 m half-width). The `max_fitness`,
`max_alignment_translation`, and `max_alignment_angle` parameters reject
poor or implausibly large NDT corrections. The `/<ns>/backend_status` topic reports `waiting_map`, `waiting_initialpose`,
`localization_committed`, or `localization_rejected`. `/<ns>/reload_map` reloads the configured
`map_path` and requires a fresh `initialpose`.

After a successful localization commit, tracking failures preserve the last
accepted map-to-odom relation while fresh FAST-LIO odometry continues to
drive TF. The observation stamp remains that of the actual accepted NDT
scan; it is never refreshed by dead reckoning. The default
`localization_tf_max_correction_age_s: 0.0` disables correction expiry;
`controller_server.max_global_correction_age: 0.0` allows the controller
to use that committed correction without imposing a separate timeout.
A positive value in either setting enforces its respective age limit.
`localization_correction_warn_age_s: 2.0` controls a diagnostic-only warning.
`/<ns>/localization_correction_status` reports `tracking`, `dead_reckoning`,
`expired` (with a configured finite limit), or `unavailable` (revoked).
This is a correction-status topic, not an odometry health heartbeat.
Stale/invalid odometry, explicit relocalization, map reload and revocation
retain their existing protections. Unbounded dead reckoning can accumulate
global position error; monitor correction age and real-world drift.

The PCD and `initialpose` must refer to the same map geometry and coordinate
datum. Metadata distinguishes that geometry from runtime ROS frame names and
the current device mount. A namespaced map label such as `robot_A/map` is
checked semantically as `map`; point and keyframe frame labels such as
`robot_A/imu_link` are checked as `imu_link`. This permits a robot in another
namespace, with its own calibrated physical mounts, to use the same PCD without
changing any stored point. A declared incompatible map convention is rejected.
Input `Odometry` must be `odom -> imu_link`, and the cloud frame must be
`imu_link`. Default input topics are relative to the robot namespace. The node
requires Ceres and PCL development packages.

### NDT search and correction limits

`initial_pose_search_xy` and `initial_pose_search_yaw_deg` describe the
initialpose search grid around the user's clicked `base_link` pose. Candidate
translations are sampled independently in X and Y within those bounds, and
candidate yaw is sampled within its bound. After refinement, the final accepted
base pose is also checked against a radial XY distance and yaw bound from the
clicked pose. This final guard prevents square-grid corners or NDT refinement
from moving the accepted answer farther from the user's initialpose than the
configured total range. `initial_pose_search_step` and
`initial_pose_search_yaw_step_deg` set candidate spacing.

`max_alignment_translation` and `max_alignment_angle` limit the NDT result
relative to the candidate pose passed to NDT, measured at `base_link`. During
normal localization that candidate is the current predicted base pose; after
initialpose search it is the selected search result. `max_fitness` rejects a
poor score. These existing parameters and NDT settings are unchanged by the
frame and origin fixes.

### Existing PCD migration

The previous backend labeled FAST-LIO's `camera_init -> body` odometry and
`cloud_registered_body` data with those legacy names. FAST-LIO's body cloud is
the IMU-origin cloud produced after applying that device's LiDAR-to-IMU
extrinsic. A mapper and localizer may use different physical mount transforms:
each device must use its own accurate calibration, and its output must still be
expressed in `imu_link`; the saved map points are already in `map` and do not
need to be moved when changing devices. For a legacy map, first verify that its
saved points were correctly transformed into the claimed map frame. Keep the
PCD bytes unchanged; update or add metadata only after checking those facts:

The loader checks frame semantics while binding each run to its configured
runtime names. The synthetic integration test writes a map in one namespace,
then loads that same PCD in another namespace with a distinct sensor mount and
checks that the stored point geometry remains unchanged. This does not make
maps with different gravity alignment, datum, or undocumented legacy
corrections compatible.

```text
frame map
runtime_map_frame <ns>/map
point_cloud_frame imu_link
runtime_imu_frame <ns>/imu_link
keyframe_pose_frame imu_link
map_convention gravity_aligned_base_origin_v1
coordinate_datum base_link_at_mapping_start
```

If a map used another physical sensor frame, a different gravity convention,
or a ground-tilt correction, do not relabel it. Recover the documented source
and target frame transform, apply that one transform to a **copy** of the PCD
and its occupancy map, then validate alignment against fixed landmarks. If the
old transform or convention is unknown, rebuild the map. The loader never
rotates or translates an old PCD; maps missing metadata produce a warning and
are loaded unchanged for deliberate manual validation.

The backend-only entry point is `ros2 launch lio_backend backend.launch.py`.
`ros2 launch lio_backend slam.launch.py robot_namespace:=robot_1
mode:=mapping output_dir:=/maps/sessions` starts FAST-LIO and the backend
together, consuming an already-running namespaced MID360 driver. For an old
map, also pass `map_path:=/maps/site/optimized_map.pcd` and publish
`/robot_1/initialpose`. For localization, use `mode:=localization` and
`map_path`. This launch starts no robot motion and publishes no TF; it expects
the selected system composition to provide `odom -> base_link` and the two
physical sensor mounts exactly once. Use the system `lidar_mapping` launch for
the complete TF tree.
The system `lidar_mapping` launch now composes FAST-LIO, the backend,
`nav2_input_bridge` (`Odometry` to `odom -> base_link` TF), a map correction
TF adapter, Nav2 FollowPath, and the co-search AreaSearch action. Co-search
relays FAST-LIO odometry to reliable `/<ns>/odom` for Nav2 and its native
engine. The `network_nav`
road planner and executor remain gated. Hardware sensor-frame alignment still
needs validation before motion is requested.

FAST-LIO initializes its world orientation by applying the minimum rotation
that sends measured gravity to world -Z. Gravity does not observe absolute yaw;
the initial horizontal heading is therefore a local convention, not a preserved
external heading. In a new mapping session with no prior PCD, `map == odom` and
the origin is the initial IMU position; `base_link` is offset by the configured
static mount. The public child frame is the physical IMU frame (`imu_link`).
`mapping.extrinsic_T/R` are generated as `T_imu_livox`, the inverse of
configured static `T_livox_imu`; online extrinsic estimation is disabled in the
MID360 system launches.

The isolated synthetic ROS integration check is in
`tests/check_lio_backend_runtime.py`. It maps with one mount, loads the saved
PCD with a second mount whose translation and rotation differ, accepts an
`initialpose`, localizes repeated IMU-frame scans, and verifies that a removed
old obstacle disappears, a stable new feature remains, and a one-frame
obstacle is excluded from the new PCD.

## Live 2D grid for map_editor

`slam.launch.py` also starts `slam_occupancy_grid_node`. It subscribes to
FAST-LIO `cloud_registered_body` and queries TF2 from the actual cloud frame at
the message timestamp before ray tracing visible scan returns. It publishes
`slam/occupancy_grid` plus `slam/map_pose` in the robot namespace. For a
supplied old map it waits for a usable `map -> odom` transform before adding any cells. The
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

## Standalone PCD height viewer

Run `bash view_pcd.sh /path/to/map.pcd`, or pass a map directory containing
`optimized_map.pcd`. The viewer is a local Python GUI and does not start ROS or
RViz. Drag the lower and upper Z sliders to filter the PCD in its coordinate
frame; drag the left mouse button on the point cloud to rotate it. The toolbar
also provides pan and zoom. Use **另存裁切後的 PCD** to export the selected
height range while retaining the source fields. Optional `--z-min` and
`--z-max` arguments set the initial range. The viewer reads ASCII, binary, and
binary-compressed PCD files. It needs `python3-numpy`, `python3-matplotlib`, and
`python3-pyqt5` (`sudo apt install python3-numpy python3-matplotlib python3-pyqt5`).


### New mapping versus incremental mapping

With no map_path, mapping retains the existing keyframe preview, loop closure,
Ceres pose graph and optimized save workflow. With map_path, incremental mapping
streams the parent PCD into a session-private disk block cache. It retains the
parent map coordinate datum and never modifies the parent PCD.

The incremental WorkingMap uses one global lattice. A read-only prior block
store and copy-on-write overlay give one logical working map, without two full
clouds in memory. The cache has an estimated resident byte budget (one third
reference, two thirds overlay), high/low watermarks, LRU and at most one
immutable asynchronous dirty write per cache. Empty overlay blocks are tombstones.
Writes are atomically renamed within the cache directory; an I/O failure pauses
mapping or export rather than reloading stale geometry. Only the occupied voxel
geometry and block metadata persist for the session. This is not a crash-recovery
journal; normal successful shutdown removes the session cache. Cache accounting
does not include the block index, transient read/copy scratch, NDT structures,
ROS messages or process RSS. Reads and pressure-induced backpressure can block
the mapping worker. Profile latency and memory on NX before deployment.

NDT targets are bounded, immutable crops of the original prior. This prevents
fresh geometry from validating its own drifting pose. The crop is reused until
the robot moves beyond its margin; it is not a second mutable map. New areas
without sufficient prior support intentionally pause permanent updates. Only
valid, fresh, geometrically observable matches permit map writes; correction
jumps reset temporary evidence. The last valid map-to-odom is retained upon
match rejection. New map and ordinary localization paths are unchanged.

Every accepted scan at the configured update rate supplies endpoint hit vetoes
and up to max_rays actual return rays in front of base_link. DDA protects the
endpoint and never votes free for unobserved space. Distinct acquisition stamps,
time-bounded evidence, opposite-vote reset and configurable hit/free thresholds
reject single-frame transient changes. Keyframes (motion or maximum elapsed
period) write occupied voxel representatives; free evidence may delete occupied
voxels without selecting a keyframe. Scan-end LiDAR origin is an approximation.
There is no historical incremental keyframe replay and no pose graph optimization.

slam/mapping_cloud is a bounded view: sampled global block representatives
and resident geometry only, without reading cold blocks or perturbing LRU.
slam/incremental_mapping_status reports estimated resident bytes, logical blocks
and cumulative added/removed voxel counts. The existing optimize_and_save_map
service exports all resident and on-disk occupied voxels once into binary
optimized_map.pcd (compatible filename; no graph optimization in incremental
mode), plus metadata, unchanged parent road files if present, and optional live
grid. The grid is not reconstructed static geometry. Save uses a staging
directory and same-directory atomic rename. ASCII and uncompressed binary
XYZ/XYZI PCD are supported; convert compressed or unsupported field layouts to
a separate compatible PCD first. Ordinary PCD localization still uses its full
map loader; very large exported maps require a later navigation-side change.
The initial implementation uses demand-loading and LRU, not spatial prefetch.

The incremental_mapping parameters in backend.yaml are engineering defaults,
not target-device performance guarantees. Test incremental_map's standalone
C++ regression (including swaps, empty-overlay tombstones, failed writeback and
online ray evidence) and ROS runtime replay before hardware use.
