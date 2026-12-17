# Foxglove operator migration (incremental, no live control enabled)

Use the independent bridge while testing navigation with use_foxglove:=false.
It listens on loopback only. Run it in the same sourced workspace and DDS
environment as navigation (CYCLONEDDS_URI=file:///home/nhy/cyclonedds-wired.xml
on the current robot). Do not start two bridges on port 8765.

Robot:
```bash
cd ~/ww/outdoor_nav_1111
source install/setup.bash
colcon build --packages-select robot_launch --parallel-workers 8
source install/setup.bash
ros2 launch robot_launch foxglove_operator.launch.py robot_namespace:=robot_1
```

Workstation:
```bash
ssh -N -L 8765:127.0.0.1:8765 nhy@192.168.81.193
```
Connect Foxglove to ws://127.0.0.1:8765.
Add 3D (fixed frame robot_1/map), Plot and Log panels. Enable /tf, /tf_static,
the map, global_path, teb_local_plan, teb_candidate_plan, teb_markers,
local_costmap/costmap and odom individually. Plot /robot_1/cmd_vel linear.x
and angular.z. A map frame is not expected until localization is established.
Only topics actually published by the robot will appear.

Raw lidar is intentionally not exposed until a bounded telemetry adapter is
available. The operator/preview_cloud and operator/live_cloud names are
reserved for that adapter; they do not yet have publishers.

This first increment is read-only; it does not add service access, launch
navigation from Foxglove, change task admission, or install a boot service.
Keep Qt Map Editor for control. Verify connection/disconnection and telemetry
load against control-loop timing before enabling a write-capable interface.
