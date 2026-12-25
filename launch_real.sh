#!/usr/bin/env bash
# Unified real-robot entry point for the current NX deployment.
# Starts the real Go2W/PX4/MID360 navigation stack and exposes Foxglove
# directly on the robot LAN at TCP 8765 (no SSH tunnel/client is started).
set -eo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
nx_env="$workspace/deploy/nx/env.sh"

usage() {
    cat <<'HELP'
Usage: ./launch_real.sh [robot_namespace:=robot_1] [fcu_url:=/dev/ttyACM0:230400]
                        [use_foxglove:=true] [other_ros_launch_args...]

Starts the real robot stack using deploy/nx/config.env and install_nx.
Foxglove listens on 0.0.0.0:8765; connect from the host to:
  ws://<NX_LAN_IP>:8765

No SSH command, SSH tunnel, or host-side SSH server is used.
To disable Foxglove explicitly, pass use_foxglove:=false.
HELP
}

for arg in "$@"; do
    case "$arg" in
        -h|--help) usage; exit 0 ;;
    esac
done

[[ -r "$nx_env" ]] || {
    echo "[launch_real] Missing NX environment loader: $nx_env" >&2
    exit 1
}
[[ -r "$workspace/deploy/nx/config.env" ]] || {
    echo "[launch_real] Missing deploy/nx/config.env." >&2
    echo "Copy deploy/nx/config.env.example and fill in the real hardware interfaces." >&2
    exit 1
}

# Load the current board-specific environment (ROS Humble, Unitree/Livox
# dependencies, install_nx, Cyclone DDS and the configured hardware NICs).
# shellcheck disable=SC1090
source "$nx_env"

[[ -r "$workspace/install_nx/local_setup.bash" ]] || {
    echo "[launch_real] Missing install_nx/local_setup.bash; build the NX workspace first." >&2
    exit 1
}

namespace="${ROBOT_NAMESPACE:-robot_1}"
fcu_url="${FCU_URL:-/dev/ttyACM0:230400}"
for arg in "$@"; do
    [[ "$arg" == robot_namespace:=* ]] && namespace="${arg#robot_namespace:=}"
    [[ "$arg" == fcu_url:=* ]] && fcu_url="${arg#fcu_url:=}"
done

has_namespace=false
has_fcu_url=false
has_foxglove=false
for arg in "$@"; do
    [[ "$arg" == robot_namespace:=* ]] && has_namespace=true
    [[ "$arg" == fcu_url:=* ]] && has_fcu_url=true
    [[ "$arg" == use_foxglove:=* ]] && has_foxglove=true
done

launch_args=()
$has_namespace || launch_args+=("robot_namespace:=$namespace")
$has_fcu_url || launch_args+=("fcu_url:=$fcu_url")
# Expose Foxglove directly on the robot LAN. nav2.py configures
# foxglove_bridge address=0.0.0.0 and port=8765.
$has_foxglove || launch_args+=("use_foxglove:=true")
launch_args+=("$@")

echo "[launch_real] workspace=$workspace"
echo "[launch_real] namespace=$namespace domain=${ROS_DOMAIN_ID:-0}"
echo "[launch_real] DDS interface: dog=${GO2W_NET_IFACE:-unset} lan=${GO2W_LAN_IFACE:-unset}"
echo "[launch_real] Foxglove: ws://<NX_LAN_IP>:8765 (direct TCP; no SSH)"
echo "[launch_real] Starting robot_launch real.launch.py"

exec ros2 launch robot_launch real.launch.py "${launch_args[@]}"
