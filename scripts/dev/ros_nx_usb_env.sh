#!/usr/bin/env bash
# Source this file to receive ROS 2 topics from the NX over its USB link.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Source this file: source scripts/dev/ros_nx_usb_env.sh' >&2
    exit 2
fi

_ros_nx_host="${ROS_NX_HOST:-192.168.55.1}"
_ros_nx_route="$(ip route get "$_ros_nx_host")" || return 1
_ros_nx_iface="$(awk '{for (i=1; i<NF; ++i) if ($i == "dev") {print $(i+1); exit}}' <<< "$_ros_nx_route")"
if [[ -z "$_ros_nx_iface" || ! -d "/sys/class/net/$_ros_nx_iface" ]]; then
    echo "Cannot identify the local interface for $_ros_nx_host" >&2
    return 1
fi
if [[ "${ROS_LOCALHOST_ONLY:-0}" != 0 ]]; then
    echo 'ROS_LOCALHOST_ONLY must be 0 for remote discovery' >&2
    return 1
fi

source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash" || return 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$_ros_nx_iface\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
printf 'NX ROS: domain=%s, middleware=%s, interface=%s\n' \
    "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$_ros_nx_iface"
unset _ros_nx_host _ros_nx_route _ros_nx_iface
