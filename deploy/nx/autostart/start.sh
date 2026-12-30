#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

# systemd supplies deployment settings; launch_real.sh owns all ROS/Unitree setup.
: "${ROS_SETUP:?Missing robot.env ROS_SETUP}"
: "${UNITREE_SETUP:?Missing robot.env UNITREE_SETUP}"

# Go2-W NIC readiness is handled by launch_real.sh; other hardware starts independently.

# A manually launched hardware stack must not be duplicated by this service.
if pgrep -f '(^|/)(ros2 launch robot_launch hardware\.launch\.py|go2w_driver_node|livox_ros_driver2_node|mavros_node|mavros_global_rate)( |$)' >/dev/null; then
    echo 'Hardware processes already running outside this service; refusing duplicate startup.' >&2
    exit 1
fi

cd "$workspace"
exec /bin/bash "$workspace/launch_real.sh" "robot_namespace:=${NAMESPACE:-robot_1}"
