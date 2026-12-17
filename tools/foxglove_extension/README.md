# Outdoor Nav Studio Foxglove Extension

This custom panel provides the Map Editor operator workflow. Use Foxglove's
native 3D, Plot and Log panels for high-volume visualization.

## Build on the x86 upper computer

```bash
cd tools/foxglove_extension
npm install
npm run build
npm run local-install
```

Restart Foxglove Studio and add the **Outdoor Nav Studio** panel. To share it
with another workstation, run `npm run package` and install the generated
`.foxe` file in Foxglove.

## Connection and visualization

Connect to `ws://<robot-wifi-ip>:8765` on a trusted robot LAN, or create an
SSH tunnel:

```bash
ssh -N -L 8765:127.0.0.1:8765 nhy@<robot-wifi-ip>
```

Then connect to `ws://127.0.0.1:8765`.

Add a native **3D** panel and select `/robot_1/telemetry/pcd_map`,
`/robot_1/telemetry/lidar`, `/tf` and `/tf_static`. Add
`/robot_1/telemetry/teb_local_plan`, `/robot_1/telemetry/teb_global_plan`
and `/robot_1/telemetry/teb_markers`. Add **Plot** panels for
`/robot_1/telemetry/odom` and `/robot_1/cmd_vel`, and a **Log** panel for
`/rosout`.

## Map editing

Editable 2D maps must be a PGM image referenced by `map.yaml`. The panel
supports obstacle paint, free-space erase, unknown/unscan, keepout mask,
point/line/rectangle/polygon tools, undo/redo, map translation/rotation and
save-as-new map bundles. The source map is never overwritten. Keepout cells
are saved in `keepout.pgm` and merged into the new `map.pgm`.

Road graph data is stored in `road_network.json` with versioned nodes and
edges (width, direction, speed limit and free-form attributes). This is an
editing artifact only; the current global planner does not yet consume it.
Selected nodes can be repositioned on the raster map. Map transforms also
transform graph node coordinates.

PCD-only maps can still be navigated using the numeric initial-pose and goal
coordinate fields; raster editing requires a PGM-backed map bundle.

## Safety

The manager validates project-relative paths, map-frame names, TF freshness
and traversable goal cells before sending a navigation goal. The bridge does
not permit arbitrary topic publication, arbitrary services or parameter
access. Keep port 8765 on a trusted LAN or use the SSH tunnel.
