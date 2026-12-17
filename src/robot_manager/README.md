# Robot Manager and Foxglove

The manager is an always-on robot-side API. It is launched with the hardware
service, not with a navigation mode. Foxglove connects over WebSocket; the
manager launches/stops navigation, owns ROS 2 Action clients, and validates
map and goal requests. No arbitrary shell command is exposed to the client.

All services are namespaced under `/<robot_namespace>/manager`:
`get_status`, `list_maps`, `start_mode`, `stop_mode`, `set_initial_pose`,
`send_goal`, `send_gps_goal`, `start_area_search`, `cancel_task`,
`save_map`, `load_editable_map`, `save_editable_map`,
`load_road_network`, and `save_road_network`.

Map paths are relative to the configured project root. The manager rejects
absolute paths, traversal and symlinks escaping the selected map directory.
Raster edits are saved to a new directory. Keepout cells are stored in
`keepout.pgm` and merged into the new occupancy map as occupied cells.

Road networks are stored in `road_network.json` with versioned node and edge
records. They are editing artifacts; the current global planner does not yet
consume the graph.

The Foxglove bridge exposes a topic and service allowlist. It does not permit
arbitrary topic publication, arbitrary services or parameter access. The
default WebSocket listener binds all interfaces; restrict port 8765 to the
trusted operator subnet or use an SSH tunnel.
