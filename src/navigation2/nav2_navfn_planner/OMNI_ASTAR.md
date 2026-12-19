# Omnidirectional SE(2) global planning

The existing NavFn plugin and its retry/temporary-block policy remain available.
Go2-W uses `nav2_navfn_planner/OmniAStarPlanner` under the existing GridBased
planner ID. The new planner uses sparse lattice states with eight one-cell
translations and two one-bin rotations, with short checked bridges to exact
start/goal coordinates. It stores yaw independently of travel direction.

The map snapshot comes from the existing global costmap. Cost 254 is a hard
occupied square; unknown follows allow_unknown. Costs 0–253 are soft, including
the current square-boundary inflation and bilateral corridor penalty. The
actual padded rectangular footprint comes from Costmap2DROS. Every primitive
is checked by a precomputed conservative swept-cell mask, with the existing
adaptive rectangular SAT sweep for nearby obstacles. All returned segments are
revalidated against the current master map. No obstacle or footprint clearance
is removed from the master costmap.

Parameters in go2w_nav2.yaml (startup configuration):
- angle_bins: initial 36, actual grid resolution comes from the costmap.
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
