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
