#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

# systemd supplies deployment settings; launch_real.sh owns all ROS/Unitree setup.
: "${GO2W_NET_IFACE:?Missing robot.env GO2W_NET_IFACE}"
: "${ROS_SETUP:?Missing robot.env ROS_SETUP}"
: "${UNITREE_SETUP:?Missing robot.env UNITREE_SETUP}"

if [[ ! -d "/sys/class/net/$GO2W_NET_IFACE" ]]; then
    echo "Configured robot DDS interface does not exist: $GO2W_NET_IFACE" >&2
    exit 1
fi
if ! ip -4 -o addr show dev "$GO2W_NET_IFACE" scope global | grep -q 'inet '; then
    echo "Waiting for IPv4 on $GO2W_NET_IFACE; systemd will retry." >&2
    exit 1
fi

# A manually launched hardware stack must not be duplicated by this service.
if pgrep -f '(^|/)(ros2 launch robot_launch hardware\.launch\.py|go2w_driver_node|livox_ros_driver2_node|mavros_node|mavros_global_rate)( |$)' >/dev/null; then
    echo 'Hardware processes already running outside this service; refusing duplicate startup.' >&2
    exit 1
fi

cd "$workspace"
exec /bin/bash "$workspace/launch_real.sh" "robot_namespace:=${NAMESPACE:-robot_1}"
