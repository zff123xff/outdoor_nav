#!/usr/bin/env bash
# Navigation only: reuse exactly the hardware/Operator DDS environment.
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$workspace"
: "${ROS_SETUP:?Missing robot.env ROS_SETUP}"
: "${UNITREE_SETUP:?Missing robot.env UNITREE_SETUP}"
: "${GPS_ROAD_MAP_DIRECTORY:?Set GPS_ROAD_MAP_DIRECTORY in gps-road.env}"
source "$ROS_SETUP"
source "$UNITREE_SETUP"
source "$workspace/setup_go2w.sh"
source "$workspace/install/local_setup.bash"
export OUTDOOR_NAV_ROOT="$workspace"
exec python3 "$workspace/deploy/nx/autostart/start_gps_road.py"
