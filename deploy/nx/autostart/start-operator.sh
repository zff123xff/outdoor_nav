#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$workspace"
source "$ROS_SETUP"
source "$UNITREE_SETUP"
source "$workspace/setup_go2w.sh"
source "$workspace/install/local_setup.bash"
export OUTDOOR_NAV_ROOT="$workspace"
exec ros2 launch outdoor_operator operator.launch.py \
    robot_namespace:="${NAMESPACE:-robot_1}" \
    workspace:="$workspace" \
    foxglove_address:="${OPERATOR_FOXGLOVE_ADDRESS:-127.0.0.1}" \
    allow_control:="${OPERATOR_ALLOW_CONTROL:-false}" \
    allow_motion:="${OPERATOR_ALLOW_MOTION:-false}" \
    allow_map_write:="${OPERATOR_ALLOW_MAP_WRITE:-false}"
