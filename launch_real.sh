#!/usr/bin/env bash
# Unified real-robot entry point. Supports the current NX deployment layout
# and the existing ~/ww/3rd + install workspace layout.
# Foxglove is exposed directly on the robot LAN at TCP 8765; no SSH tunnel.
set -eo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() {
    cat <<'HELP'
Usage: ./launch_real.sh [robot_namespace:=robot_1] [fcu_url:=/dev/ttyACM0:230400]
                        [use_foxglove:=true] [other_ros_launch_args...]

Loads the real hardware environment, then starts robot_launch real.launch.py.
Foxglove listens on 0.0.0.0:8765; connect from the host to:
  ws://<ROBOT_LAN_IP>:8765

No SSH command or SSH tunnel is started.
Pass use_foxglove:=false to disable the WebSocket bridge.
HELP
}

for arg in "$@"; do
    case "$arg" in
        -h|--help) usage; exit 0 ;;
    esac
done

# Prefer the new self-contained NX deployment when it is fully installed.
# Otherwise retain compatibility with the live ~/ww/3rd + install layout
# used by the existing hardware service.
if [[ -r "$workspace/deploy/nx/env.sh" &&
      -r "$workspace/deploy/nx/config.env" &&
      -r "$workspace/install_nx/local_setup.bash" ]]; then
    echo "[launch_real] using deploy/nx environment"
    # shellcheck disable=SC1090
    source "$workspace/deploy/nx/env.sh"
    install_setup="$workspace/install_nx/local_setup.bash"
else
    echo "[launch_real] using setup_go2w.sh compatibility environment"
    [[ -r "$workspace/setup_go2w.sh" ]] || {
        echo "[launch_real] Missing setup_go2w.sh" >&2
        exit 1
    }
    # shellcheck disable=SC1090
    source "$workspace/setup_go2w.sh"
    install_setup="$workspace/install/local_setup.bash"
fi

[[ -r "$install_setup" ]] || {
    echo "[launch_real] Missing workspace install setup: $install_setup" >&2
    echo "[launch_real] Build the workspace for this machine architecture first." >&2
    exit 1
}
# shellcheck disable=SC1090
source "$install_setup"

namespace="${ROBOT_NAMESPACE:-robot_1}"
fcu_url="${FCU_URL:-/dev/ttyACM0:230400}"
has_namespace=false
has_fcu_url=false
has_foxglove=false

for arg in "$@"; do
    case "$arg" in
        robot_namespace:=*) has_namespace=true; namespace="${arg#robot_namespace:=}" ;;
        fcu_url:=*) has_fcu_url=true; fcu_url="${arg#fcu_url:=}" ;;
        use_foxglove:=*) has_foxglove=true ;;
    esac
done

launch_args=()
if [[ "$has_namespace" == false ]]; then
    launch_args+=("robot_namespace:=$namespace")
fi
if [[ "$has_fcu_url" == false ]]; then
    launch_args+=("fcu_url:=$fcu_url")
fi
# nav2.py already configures foxglove_bridge with address=0.0.0.0,
# port=8765. This makes it reachable directly from the host over the LAN.
if [[ "$has_foxglove" == false ]]; then
    launch_args+=("use_foxglove:=true")
fi
launch_args+=("$@")

echo "[launch_real] workspace=$workspace"
echo "[launch_real] namespace=$namespace domain=${ROS_DOMAIN_ID:-0}"
echo "[launch_real] DDS interface: dog=${GO2W_NET_IFACE:-unset} lan=${GO2W_LAN_IFACE:-unset}"
echo "[launch_real] Foxglove: ws://<ROBOT_LAN_IP>:8765 (direct TCP; no SSH)"
echo "[launch_real] Starting robot_launch real.launch.py"

exec ros2 launch robot_launch real.launch.py "${launch_args[@]}"
