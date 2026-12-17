# Foxglove operator studio

The operator UI is split into three pieces:

1. Foxglove native 3D / Plot / Log panels for visualization.
2. The robot-side `robot_manager` ROS 2 package for lifecycle, map and task APIs.
3. The TypeScript `tools/foxglove_extension` panel for navigation, mapping, raster editing and road-network editing.

## Robot build and startup

The existing workspace layout is retained. There are no extra `build_*` or
`install_*` directories.

```bash
cd ~/ww/outdoor_nav_1111
source /opt/ros/humble/setup.bash
source ~/ww/3rd/unitree_ros2/cyclonedds_ws/install/local_setup.bash
colcon build --parallel-workers 8 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The robot's `setup_go2w.sh` builds a Cyclone DDS configuration with only
`GO2W_NET_IFACE`. `GO2W_LAN_IFACE` remains available for SSH and Foxglove
WebSocket, but is not added to DDS. An explicit custom DDS file can be selected
with `CYCLONEDDS_URI_OVERRIDE`.

The systemd hardware launch starts Go2-W, MID360, `robot_manager`,
`telemetry_bridge` and (unless disabled) `foxglove_bridge`. Navigation
modes are started/stopped through the manager.

```bash
sudo apt install ros-humble-foxglove-bridge
sudo systemctl restart outdoor-real.service
```

For a manual hardware launch, stop the systemd service first to avoid duplicate
drivers, then use the project launcher so the single-interface DDS environment
is applied before ROS nodes start:

```bash
cd ~/ww/outdoor_nav_1111
bash launch_real.sh
```

To keep Foxglove bound to loopback and connect through SSH:

```bash
bash launch_real.sh foxglove_address:=127.0.0.1
```

Check the manager and bridge:

```bash
ros2 service list | grep /robot_1/manager
ss -lntp | grep 8765
```

## Upper-computer extension

On the x86 upper computer:

```bash
cd outdoor_nav/tools/foxglove_extension
npm install
npm run build
npm run local-install
```

Restart Foxglove Studio, add the **Outdoor Nav Studio** custom panel, and
connect to `ws://<robot-wifi-ip>:8765` on a trusted operator LAN. To bind the
bridge only to loopback, start with `foxglove_address:=127.0.0.1` and use an SSH tunnel:

```bash
ssh -N -L 8765:127.0.0.1:8765 nhy@<robot-wifi-ip>
```

Then connect to `ws://127.0.0.1:8765`.

The bridge exposes only an explicit topic allowlist and
`/<namespace>/manager/*` service allowlist. It does not expose arbitrary
client topic publication, parameters or arbitrary ROS services. The default
server bind address is all interfaces; restrict port 8765 to the trusted
operator subnet or use the SSH tunnel.

## Recommended native panels

Add a **3D** panel and configure its fixed frame as `robot_1/map`:

- `/robot_1/telemetry/pcd_map`: decimated static PCD map, republished every 15 seconds
- `/robot_1/telemetry/map`: static occupancy map, republished every 15 seconds
- `/robot_1/telemetry/lidar`: latest live cloud, 2 Hz, max 15k points
- `/tf` and `/tf_static`
- `/robot_1/telemetry/teb_local_plan`
- `/robot_1/telemetry/teb_global_plan`
- `/robot_1/telemetry/teb_markers`

Add **Plot** panels for `/robot_1/telemetry/odom` and
`/robot_1/cmd_vel`. Add a **Log** panel for `/rosout`; the custom panel
also shows `/robot_1/manager/log`.

## Editing contracts and limitations

- Editable 2D maps must be a PGM image referenced by `map.yaml`. PNG/JPEG map
  images and direct 3D PCD editing are not implemented in this first version.
- Obstacle paint, free-space erase, unknown cells, keepout masks, point/line/
  rectangle/polygon tools, undo/redo and map translation/rotation are supported.
- Save always creates a new child directory; the source map is never overwritten.
  Keepout cells are retained as `keepout.pgm` and also merged into the output
  map's occupied cells so the normal map layer observes the restriction.
- Road graph data is stored in `road_network.json` with versioned nodes and
  edges (width, direction, speed limit and free-form attributes). It is an
  editing artifact; the current global planner does not yet consume it.
- The manager checks project-relative paths, map-frame names, TF age and
  traversable goal cells. It is not a substitute for the existing navigation
  velocity gate, collision checking or physical emergency stop.
