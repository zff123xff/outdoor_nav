#!/usr/bin/env bash
# Simulator process/sensors are independently supplied; no hardware launch.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == -h || "${1:-}" == --help ]]; then
    echo 'Usage: bash launch_sim.sh [robot_namespace:=robot_1] [allow_control:=true] [allow_motion:=true]'
    echo 'Starts only Operator. Simulator must supply the same sensor, LIO and FCU interfaces.'
    exit 0
fi
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$root/install/local_setup.bash"
cd "$root"
exec ros2 launch outdoor_operator operator.launch.py simulation:=true workspace:="$root" "$@"
