# Road-network global planning

The existing road editor saves `net.yaml` beside the PCD / occupancy map.
All stored edges are bidirectional. The planner reads the file in its original
section format (not standard YAML), uses XY in the selected map frame, and
does not rewrite node metadata or the Z/LLA columns.

## Start

In the operator navigation panel choose PCD / grid navigation, select the map
directory, and choose **路网规划 + Omni A*** in 全局规划方式. Save any road
editing changes before planning. The normal planner remains the default.
For a direct launch add `global_planner_mode:=road` to the existing
`real.launch.py nav_mode:=network_nav map_directory:=...` command.

Road mode needs a valid, nonempty net.yaml in that map directory, the existing
PCD/grid localization and the existing global costmap. It does not use Tomogram
or GPS navigation. It does not add a TF publisher or change localization.
The StartMode service has a new global_planner_mode string (empty = normal);
rebuild outdoor_operator on the robot and update the extension together.

## Optional GPS control points

The original section format accepts an optional `gps_reference:` section.
Each line is `node_id latitude longitude altitude`, for example:

```text
gps_reference:
7 30.8135729 120.8344527 9.667596
8 30.8135950 120.8345539 9.800000
```

Each reference must name an existing unique node and contain finite valid
geographic coordinates. There is no fixed reference count: zero or one can be
saved and used by the existing LiDAR planner. For GPS coordinate alignment,
`RoadGraph.georeference()` requires at least two geometrically distinct
references and fits all saved references at unit scale. It produces the map
origin LLA, counterclockwise map-to-ENU yaw, baseline and residuals, without a
fixed minimum baseline or RMS gate. For two anchors choose a long baseline;
additional anchors improve diagnostics. Verify independent points before
using any alignment for motion.

In Operator's 3D road editor, select a node, enter its GPS LLA and click
Set/update reference. Existing references are listed and highlighted green;
the computed origin, yaw and fit error update automatically. Save net.yaml
to persist the draft. Undo and discard work for references as well. Moving or
deleting a node invalidates/removes that node's GPS reference (undo restores
it). Ordinary LiDAR road planning accepts and validates the optional section
but ignores it when planning; no changes to node/edge positions or directions.

GPS map alignment data and the solver are ready for use; GPS road-mode launch
and TF/goal coordinate conversion are **not** wired by this topology change.
The legacy GPS JSON remains a waypoint collection.

## Packages

- `nav2_navfn_planner`: existing NavFn plugin only.
- `nav2_omni_astar_planner`: Omni A* search and the shared SE2Planner ROS
  costmap/parameter/Path integration (exported core library, separate from
  plugin registration).
- `nav2_road_network_planner`: graph parsing, graph search, route synthesis and
  the road plugin; depends on the Omni planner.
- `nav2_util`: common rectangle sweep geometry used by both NavFn and Omni.

The plugin IDs changed from the former nav2_navfn_planner namespace. The
operator's planner selection and the GridBased parameter names are unchanged.
Update custom parameter files to use the new IDs and rebuild the packages
in the same overlay, removing stale installed copies of the retired plugins
if using an incremental install.

## Planning

- The `nav2_road_network_planner/RoadNetworkPlanner` plugin uses the same options, costmap snapshot, padded rectangle,
  and swept collision checks as `nav2_omni_astar_planner/OmniAStarPlanner`.
- Read the saved graph on each planning request; changes apply to the next
  plan, not a FollowPath action already executing.
- Project robot and target onto the closest nonzero-length edge, inserting
  virtual vertices. If both projections are on the same edge, split it
  together and search the real subsegment in either direction.
- A* searches oriented arcs with Euclidean edge length. Both directions are
  constructed internally. An edge or a transition with a blocked swept
  rectangle is skipped; other graph routes between the same projections are
  searched. Road crossings are not connected unless their node IDs are shared.
- Omni A* connects the start to the first road heading and the last road pose
  to the target. Both joins and the target position must be exact; the final
  heading policy is inherited from the existing planner configuration.
- Road translations and junction rotations use the existing min translation
  and rotation resolutions (default config 0.1 m and 5 degrees). Rotations
  retain individual poses with identical XY and distinct yaw.
- Merge all poses in one nav_msgs/Path in the existing map frame and check
  it again against the live global costmap. net_navigator publishes the full
  route and submits it via FollowPath, without resampling in the navigator.
  Existing TEB orientation-aware guide processing, local avoidance and
  controller failure/replanning behavior remain unchanged.

The first version uses fixed nearest-edge attachment points: if those cannot
be connected or are in disconnected components, planning fails instead of
using an unrelated road or silently falling back to unconstrained planning.
The search does not convert local dynamic obstacles into persistent graph
edge closures. Static blocked edges and turns are handled by graph search;
dynamic local avoidance remains TEB's responsibility. Existing Omni search
time and iteration parameters apply per connector call; no new timestamp,
off-route distance, or retry gate is introduced.

## Diagnostics and tests

Planner logs use `[ROAD_NETWORK]` (road_path, road_entry_failed,
road_exit_failed, road_no_path or live_map_collision).
The graph distance in cost is the road section length, not connector cost.
Current full route is visible through the existing global path topic.

Standalone tests:
```bash
g++ -std=c++17 -O2 \
  -I src/navigation2/nav2_util/include \
  -I src/navigation2/nav2_omni_astar_planner/include \
  -I src/navigation2/nav2_road_network_planner/include \
  src/navigation2/nav2_road_network_planner/test/test_road_network.cpp \
  -o /tmp/test_road_network
/tmp/test_road_network
```

### GPS + PCD road navigation

In Outdoor Nav Studio, select GPS navigation and the road + Omni A* option.
Select/preview a PCD directory and use the GPS panel to select existing
road nodes in 3D, add/update/delete their geographic references, and save
at least two GPS reference nodes in its net.yaml. The first saved reference provides the GPS ENU origin; all
references fit a unit-scale rotation constrained to map the first reference
node exactly to ENU (0,0,0). The original map coordinate system remains unchanged.
Check RMS and maximum error across reference nodes in the launch log.
GPS-road PCD previews use the same transform on the visualization-only
operator_preview frame. Set the 3D fixed frame to operator_preview; preview
picks are converted back to original map coordinates before road editing.
With one reference the preview centers on that node without ENU rotation;
with no references it uses the original map origin. Neither case starts GPS-road navigation.
The GPS goal frame is the robot's ENU odom frame, and the only map->odom
publisher provides the inverse fitted transformation. FCU origin requests and
readback alignment use the selected reference via the temporary launch YAML;
the source YAML and maps are not rewritten.

The existing Task interface is unchanged. GPS point/patrol/multi-point tasks
send an ENU NavigateToPose goal; net_navigator transforms it into map for the
road planner, which uses Omni A* connectors. The local controller follows the
resulting path using the existing TF and costmaps. GPS localization readiness,
rather than NDT backend state, gates the road navigator. No NDT/AMCL or
navigation FAST-LIO is launched by this mode.

Direct launch (hardware must already be running):

    ros2 launch robot_launch real.launch.py nav_mode:=gps_navigation global_planner_mode:=road map_directory:=/absolute/map/folder map_source:=pcd map_path:=/absolute/map/folder/optimized_map.pcd

Ordinary GPS navigation continues to use the straight planner when road mode is
not selected. Road graph edits require a restart to apply a new alignment.

LiDAR PCD previews also use the optional first GPS reference for display if available. With no graph or no GPS reference they retain the original map origin. This never changes LiDAR localization or road-planning map coordinates.
