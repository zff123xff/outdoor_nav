# TEB local navigation (Go2-W, Humble)

## Source and architecture

TEB is vendored as ordinary tracked source in `src/navigation2/teb_vendor`:
- [TU Dortmund Humble TEB](https://github.com/rst-tu-dortmund/teb_local_planner/tree/630a22e88dc9fd45be726a762edbb5b776bef231), commit 630a22e88dc9fd45be726a762edbb5b776bef231, BSD core; teb_msgs retains its Apache-2.0 manifest.
- [costmap_converter_msgs](https://github.com/rst-tu-dortmund/costmap_converter/tree/9565858432664e9cfe0b3556e1809336c4ab06d4), commit 9565858432664e9cfe0b3556e1809336c4ab06d4, BSD message definitions only. The converter implementation and GPL tracker are not imported.
- Upstream core optimization edges and g2o solver are retained. The ROS integration uses the live lethal grid rather than DWB or converter plugins, the shared planar TF utility, and full padded-footprint feasibility and command-sweep tests. Upstream demo scripts/configs are not installed; Go2-W has one production YAML.

NavFn and GPS Straight Planner still publish the mission guide. FollowPath and FollowTarget retain their IDs and position/pose goal checkers. TEB optimizes a finite local portion of the guide. No local Theta*, RPP or PathHysteresis is compiled from this repository. Generic Nav2 libraries remain available; the deployed configuration loads only TEB.

## Map policy

Global static trinary occupancy + local rolling temporal ObstacleLayer. No InflationLayer in either Go2-W costmap. Only raw cost 254 enters TEB optimization as a square-cell obstacle for the convex polygon optimizer (local spatial horizon plus margin); unknown 255 and soft costs are traversable. Retained occupied cells still require measured ray clearance. The 70 x 43 cm physical footprint is the optimizer polygon; the independent grid feasibility and command check uses the padded 80 x 53 cm polygon against occupied cell squares, including interiors and map boundaries. TEB's 0.20 m obstacle distance and 0.35 m soft influence distance are optimization settings, not a hard 20 cm clearance guarantee. Removing inflation means NavFn is a centre-cell guide planner; a too-narrow global route may be rejected locally, and global replanning may be required. No claim of guaranteed clearance for all global paths.

Initial local horizon 8 m, 20 Hz target, single trajectory, four inner / three outer iterations. Homotopy remains disabled pending bounded topology search. Initial yaw rate cap 0.4 rad/s, reverse cap 0.1 m/s, no lateral motion. Check actual drive limits, dynamic foot envelope and braking on hardware before increasing limits. Command sweep is sampled and based on configured acceleration, not a certified stop-distance guarantee. The existing controller freshness and velocity permission gate are retained.

## Build

From the existing workspace with the same Humble underlay and hardware dependencies:
```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --build-base build_teb --install-base install_teb \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install_teb/setup.bash
ros2 pkg prefix teb_local_planner
```
Use a fresh build/install pair; old overlay RPP packages and stale Nav2 ABI must not be loaded. For deployment adjust any scripts sourcing install/ or install_nx/ to the chosen fresh install, or rebuild those directories from scratch after stopping processes. System dependency ros-humble-libg2o and libsuitesparse-dev must be available for target architecture; do not mix g2o versions. Verify with ldd and actual loaded library paths.

## Visualization and tests

- /robot_N/global_path: actual mission/global guide
- /robot_N/teb_global_plan: TEB retained reference
- /robot_N/teb_candidate_plan: latest finite optimized candidate, including rejected trajectories (yellow)
- /robot_N/teb_local_plan: path passing TEB's local checks in odom (purple); cleared on TEB failure. ControllerServer still independently gates command freshness and publication.
- /robot_N/teb_poses, /robot_N/teb_markers, /robot_N/teb_feedback: optional diagnostic messages (feedback off by default)
- /robot_N/local_costmap/lethal_obstacles: binary OccupancyGrid (254 -> 100, soft/inscribed -> 0, unknown -> -1), enabled by publish_lethal_obstacles: true; use this in RViz to display only lethal cells.
- /robot_N/local_costmap/costmap: full master costmap; /robot_N/local_costmap/costmap_raw: raw nav2_msgs/Costmap for diagnostics; /robot_N/local_costmap/published_footprint.
- [TEB_CYCLE], [TEB_TRAJECTORY_BLOCKED], [TEB_HORIZON_SHRINK], [TEB_COMMAND_BLOCKED], [TEB_TF] logs

Run `colcon test --packages-select teb_local_planner nav2_util nav2_costmap_2d`, then `python3 tests/controller_costmap_lifecycle_smoke.py` and `python3 tests/teb_action_stop.py` in an isolated ROS domain with the expected install layout. Check plugin configure/cleanup/reconfigure, transform freshness, unknown-space traversal, a lethal cell completely inside the footprint, rotated corners, out-of-map pose, stationary obstacle and dynamic clearing, narrow passage, final pose yaw, control time (P95 and maximum), and measured stopping distance in simulation before any live robot test.

The pure C++17 lethal geometry helper was independently compiled with -Wall -Wextra -Werror and tested for contact, interior collision, positive clearance, rotation, invalid polygon and all 256 cost values; its git blob hash was checked. Full ROS compilation, lifecycle/trajectory integration tests, and NX performance remain unverified in the current editing environment.

The convex polygon residual now uses signed separation from actual lethal squares (negative minimum separating translation when overlapping), rather than unsigned centre-to-edge distance. The optimizer uses the physical polygon; hard checks retain the padded polygon. Relative obstacle side association is translation invariant. Recovery shrinks the local pose count and rebuilds via points without changing the server mission goal. Full ROS build and NX runtime latency must be revalidated after this change.

## Rearward-guide heading alignment

Go2-W enables a TEB pre-optimization heading state. It samples the retained
local guide 0.6 m along its arc, enters when the heading error exceeds 90
degrees and exits at 20 degrees or less. While active, linear command is
zero; rotation direction is latched across the pi branch cut, with reset
on a materially changed goal/guide. Wait for measured translation (and
opposing rotation) to subside before turning. Angular commands respect the
configured angular cap, proportional/braking envelope and command ramp.
The existing sampled padded-footprint sweep is reused and extended over
the selected remaining turn; no forced turn through obstacles, no automatic
opposite-side or curved-turn fallback. A blocked turn raises a controller
exception, so the existing zero-command and patience behavior applies.
The controller's final freshness and permission gates still apply. A
zero-command handoff clears the previous band before normal TEB resumes.
Near the actual final position the regular goal checker retains endpoint
yaw ownership. Candidate/local paths are cleared during alignment because
no TEB band is optimized in that cycle.

Parameters (configure-time): heading_alignment_enabled,
heading_alignment_enter_angle, heading_alignment_exit_angle,
heading_alignment_lookahead. FollowTarget inherits the Go2-W settings.
Logs: [TEB_HEADING_ALIGN] and [TEB_HEADING_ALIGN_BLOCKED].
Verify rearward targets, replans around +/-pi, rotation blocked by a
nearby lethal cell, handoff, stop behavior, and actual angular acceleration
on hardware/simulation. The sampled sweep and command ramp are not
certified continuous collision or actuator braking guarantees.

## Independent PCD control timestamps

PCD network navigation enables use_independent_localization_correction.
Local robot pose is the latest odom<-base_link TF, bounded by max_pose_age
(0.3 s). The LIO backend publishes localization_correction (reliable,
transient local, depth 1), a nav2_msgs/LocalizationCorrection data message
containing the committed map<-odom transform, original accepted NDT
observation time, validity deadline, epoch and valid flag. It is not a TF
publisher. Revocations on reload and relocalization change the epoch;
the backend deadline cannot be extended by the controller. The controller
also limits correction observation age with max_global_correction_age
(default 2.0 s). Missing, invalid, expired or frame-mismatched snapshots stop
navigation; no fallback to old map TF.

One frozen correction projects the complete original mission guide into odom
per cycle. The projected guide is shared by goal checks, feedback and TEB.
TEB retains the previously pruned prefix on ordinary projection updates.
A correction jump (>0.25 m at the robot or >10 degrees orientation change),
new epoch or first cycle resets the band, heading state and goal checker.
A correction revoked/expired or materially changed during computation rejects
the command. Existing data timeout, costmap and command collision checks,
permission gate and TF publishers remain unchanged. GPS and grid/AMCL modes
retain the common-time implementation. [CONTROL_DATA_AGES] reports both
local odometry and accepted correction ages; [CONTROL_CORRECTION_UNAVAILABLE],
[CONTROL_CORRECTION_RESET], and correction_available/correction_fresh fields
distinguish failures. Existing global planner/readiness and map TF
consumers are not changed. Rebuild the workspace including nav2_msgs,
nav2_core, nav2_controller, teb_local_planner, lio_backend and robot_launch.

Hardware acceptance: inject delayed global TF with fresh local odometry;
ensure fresh committed corrections permit control; stale local pose,
revoked/expired corrections, stale map observations and large mid-cycle
correction changes reject motion; verify GPS/grid launch and progress on
self-crossing paths. This separates correction latency from odometry latency,
not a guarantee that the odometry or costmap is fresh.
