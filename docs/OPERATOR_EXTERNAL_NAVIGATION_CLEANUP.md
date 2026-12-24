# Operator external navigation cleanup
On control-enabled operator startup, after the namespace lock is acquired, robot_manager cleans up explicitly identified local external navigation processes (including lidar_deskew). It matches same Linux UID, ROS_DOMAIN_ID, namespace, package/executable and node name. It uses PID file descriptors to avoid signaling a recycled PID. SIGINT -> SIGTERM -> SIGKILL is bounded. A real.launch.py process with the explicit navigation_only:=true ownership marker (or all four legacy hardware flags explicitly false) can be stopped before its remaining child nodes. The marker distinguishes it from older integrated launch processes still running during migration. Full-stack launch parents, hardware drivers, MAVROS, other namespaces and remote hosts are not stopped. Read-only operator never signals external processes. Set cleanup_external_navigation:=false to opt out. Any still-visible external navigation or matching live process blocks a new navigation stack rather than being ignored.

Stop robot motion first. Manual cleanup (stop active operator before --apply):
    cd ~/ww/outdoor_nav_1111
    source install/setup.bash
    ros2 run outdoor_operator external_navigation_cleanup.py --workspace "$PWD" --namespace robot_1
    ros2 run outdoor_operator external_navigation_cleanup.py --workspace "$PWD" --namespace robot_1 --apply

The first command previews matches, the second obtains the same operator lock and signals them. Use the same ROS_DOMAIN_ID as the robot. If nodes remain visible, check for a different workspace/UID, remote publisher or a service that restarts the stack; stop that launch/service deliberately rather than broad process-name killing.
