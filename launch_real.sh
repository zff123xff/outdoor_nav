#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
role="${1:-hardware}"
case "$role" in hardware|operator) [[ $# == 0 ]] || shift;; -h|--help)
    echo 'Usage: bash launch_real.sh [hardware|operator] [ROS launch arguments]'
    echo 'Default hardware; operator is the independent control panel. Configure deploy/nx/autostart/robot.env.'
    exit 0;; *) role=hardware;; esac
# systemd already loads robot.env. Manual invocation uses the same settings.
if [[ -r "$root/deploy/nx/autostart/robot.env" ]]; then
    set -a
    source "$root/deploy/nx/autostart/robot.env"
    set +a
fi
namespace="${NAMESPACE:-robot_1}"
for arg in "$@"; do [[ "$arg" != robot_namespace:=* ]] || namespace="${arg#robot_namespace:=}"; done
ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
unitree_setup="${UNITREE_SETUP:-$HOME/ww/3rd/unitree_ros2/cyclonedds_ws/install/local_setup.bash}"
livox_setup="${LIVOX_SETUP:-$root/nx_deps/livox_ws/install/local_setup.bash}"
set +u
source "$ros_setup"
source "$unitree_setup"
[[ ! -r "$livox_setup" ]] || source "$livox_setup"
source "$root/setup_go2w.sh"
source "$root/install/local_setup.bash"
set -u
cd "$root"
if [[ "$role" == operator ]]; then
    exec ros2 launch outdoor_operator operator.launch.py \
        robot_namespace:="$namespace" workspace:="$root" \
        foxglove_address:="${OPERATOR_FOXGLOVE_ADDRESS:-127.0.0.1}" \
        allow_control:="${OPERATOR_ALLOW_CONTROL:-false}" allow_motion:="${OPERATOR_ALLOW_MOTION:-false}" \
        allow_map_write:="${OPERATOR_ALLOW_MAP_WRITE:-false}" \
        allow_fcu_parameter_writes:="${OPERATOR_ALLOW_FCU_PARAMETER_WRITES:-false}" "$@"
fi
if ! ip -4 -o addr show dev "$GO2W_NET_IFACE" scope global | grep -q 'inet '; then
    echo "Waiting for IPv4 on $GO2W_NET_IFACE" >&2
    exit 1
fi
if pgrep -f '(^|/)(ros2 launch robot_launch hardware\.launch\.py|go2w_driver_node|livox_ros_driver2_node|mavros_node)( |$)' >/dev/null; then
    echo 'Existing hardware processes detected; refusing duplicate start.' >&2
    exit 1
fi
args=(robot_namespace:="$namespace" use_rtsp_camera:="${USE_RTSP_CAMERA:-true}" fcu_url:="${MAVROS_FCU_URL:-/dev/ttyACM0:230400}")
[[ -z "${CAMERA_PARAMS_FILE:-}" ]] || args+=(camera_params_file:="$CAMERA_PARAMS_FILE")
# Run auto-arming inside the hardware bridge timer rather than an orphan shell loop.
exec ros2 launch robot_launch hardware.launch.py "${args[@]}" "$@"
