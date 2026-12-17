#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
# systemd supplies robot.env; do not depend on interactive .bashrc.
: "${GO2W_NET_IFACE:?Missing robot.env GO2W_NET_IFACE}"
: "${ROS_SETUP:?Missing robot.env ROS_SETUP}"
: "${UNITREE_SETUP:?Missing robot.env UNITREE_SETUP}"
for iface in "$GO2W_NET_IFACE" "${GO2W_LAN_IFACE:-}"; do
    [[ -n "$iface" ]] || continue
    if ! ip -4 -o addr show dev "$iface" scope global | grep -q 'inet '; then
        echo "Waiting for IPv4 on $iface; systemd will retry." >&2
        exit 1
    fi
done
# A manually launched hardware stack must not be duplicated by this service.
if pgrep -f '(^|/)(ros2 launch robot_launch hardware\.launch\.py|go2w_driver_node|livox_ros_driver2_node|mavros_node|mavros_global_rate)( |$)' >/dev/null; then
    echo 'Hardware processes already running outside this service; refusing duplicate startup.' >&2
    exit 1
fi
source "$ROS_SETUP"
source "$UNITREE_SETUP"
cd "$workspace"
exec /bin/bash "$workspace/launch_real.sh" "robot_namespace:=${NAMESPACE:-robot_1}"
