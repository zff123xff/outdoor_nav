# Omnidirectional SE(2) global planning

The existing NavFn plugin and its retry/temporary-block policy remain available.
Go2-W uses `nav2_omni_astar_planner/OmniAStarPlanner` under the existing GridBased
planner ID. The planner uses one sparse SE(2) lattice with eight translation
directions and two in-place rotation directions. In open space it uses
0.20 m / 20 degree increments; near obstacles or the goal it also expands
0.05 m / 5 degree increments. Both levels share the same fine state key,
anchored at the costmap origin. Fine states outside the transition band
can move toward coarse alignment only through checked motion, never snapping.
Exact endpoints are connected by checked bridges. Yaw is independent of
travel direction.

The map snapshot comes from the existing global costmap. Cost 254 is a hard
occupied square; unknown follows allow_unknown. Costs 0–253 are soft, including
the current square-boundary inflation and bilateral corridor penalty. The
actual padded rectangular footprint comes from Costmap2DROS. A per-snapshot
separable Euclidean distance transform measures distance to hard occupied cell
centres. Subtract half a cell diagonal and the query offset; also account for
the map boundary. This is a conservative lower bound on square clearance.
If the midpoint clearance exceeds the padded circumscribed radius plus half
the translation length, the entire primitive is free even during rotation.
Otherwise use the existing adaptive rectangular SAT sweep. No distance-field
value alone rejects a candidate. All returned segments are revalidated against
the snapshot and current master map. No obstacle or footprint clearance is
removed from the master costmap.

Parameters in go2w_nav2.yaml (startup configuration):
- min_translation_resolution: 0.05 m, independent of costmap resolution.
- min_rotation_resolution: 0.08726646259971647 rad (5 degrees); the full circle
  must be divisible into integer bins (within 1e-6 rad).
- coarse_resolution_ratio: 4; both increments are multiplied by this integer.
  Fine angle-bin count must divide evenly by the ratio and at least four
  coarse heading bins must remain. A ratio of 1 uses a single fine scale.
- transition_coefficient: 1.0; refine when clearance is at most
  padded outer radius + coefficient * sqrt(2) * coarse translation step,
  or within two coarse steps of the goal. Higher values enlarge the band.
- analytic_max_length: 2.0 m; checked straight goal connections with yaw
  interpolation are incumbent candidates, not immediate successes. Zero
  disables long connections (short endpoint bridges remain). Costs are sampled
  at intervals no larger than half a source grid cell. Long connections are
  emitted with spacing <= coarse translation resolution.
- cost_penalty: multiplier for soft centerline cost averaged along each primitive.
- rotate_penalty, lateral_penalty, reverse_penalty: nonnegative motion preferences
  (rotation weight must be positive). They do not prohibit any motion.
- max_planning_time, max_iterations: search budget (snapshot and final validation
  add overhead); a collision-free endpoint inside tolerance may be returned if
  the exact goal cannot be found. No incomplete route outside tolerance is returned.
- require_goal_heading: false matches the default position goal checker.
  Set true when the global mission requires the requested terminal yaw.

TEB keeps the explicit guide yaw, interpolates it during progress matching, and
does not advance past an unfinished same-position rotation. During the turn,
the selected local endpoint carries the turn target yaw, with the same collision
and command gates as ordinary TEB. The global yaw is an initialization and local
endpoint reference; intermediate TEB states can optimize their yaw. Existing
homotopy alternatives remain enabled and use independently seeded body yaw.
The velocity gate and driver already forward linear.y.

For a full rollback to the previous Go2-W profile, select NavfnPlanner, disable
respect_guide_orientation, set global_plan_overwrite_orientation true,
heading_alignment_enabled true, max_vel_y 0, max_vel_x_backwards 0.1,
allow_init_with_backwards_motion false, weight_kinematics_nh 1000 and
weight_kinematics_forward_drive 100. The legacy footprint retry settings remain
in YAML. Changing planners or the startup TEB settings requires restart.

Limitations: lattice resolution/angle discretization can exclude feasible
continuous configurations (especially center positions between grid cells).
There is no distance transform, 2D obstacle heuristic, long analytic expansion,
or measured Jetson timing yet. Full ROS 2 build and controlled hardware testing
are required before operating near obstacles. The goal checker still determines
mission completion; the position-only checker does not enforce final yaw.
