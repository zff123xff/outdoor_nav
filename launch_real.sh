#!/usr/bin/env bash
# Physical navigation entry. Mode inspection never sources hardware environments.
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
namespace="${NAMESPACE:-robot_1}"
mode=gps_navigation
describe=false
full_stack=false
launch_args=()
hardware_args=()
hardware_lio_override=false
gps_cloud_override=false

for argument in "$@"; do
    case "$argument" in
        -h|--help)
            cat <<'HELP'
Usage: bash launch_real.sh [robot_namespace:=robot_1]
       bash launch_real.sh [use_mavros:=true|false] [fcu_url:=/dev/ttyACM0:230400]
       bash launch_real.sh [use_rtsp_camera:=true|false] [use_camera_preview:=true|false]
                           [camera_params_file:=/path/to/camera.yaml]
       bash launch_real.sh --full-stack nav_mode:=gps_navigation|lidar_mapping|network_nav
       bash launch_real.sh --describe-mode [nav_mode:=...]

Default startup runs Go2-W, MID360, MAVROS, the auxiliary FAST-LIO and optional RTSP camera.
Use enable_lio_velocity_aiding:=false only in hardware startup to disable the auxiliary.
params_file:=... supplies shared mounts. Start navigation
from map_editor after selecting a mode and submitting a task. MAVROS remains
running across navigation mode changes. Override its FCU URL with fcu_url:=...
or MAVROS_FCU_URL; use_mavros:=false disables it.
--full-stack restores direct mode startup for command-line operation; GPS mode
uses an existing MAVROS by default (legacy embedded MAVROS is opt-in).
use_gps_lio_cloud:=auto|true|false selects the external auxiliary cloud in GPS
navigation only. Auto uses it for a real GPS stack with use_mid360:=false;
legacy embedded MID360 and simulated runs default to the existing deskew path.
GPS navigation aligns FCU odometry to its navigation YAML reference without FCU writes
unless use_auto_origin:=false (for prealigned simulation odometry).

gps_navigation   Outdoor GPS/MAVROS navigation and existing primitives.
lidar_mapping    Indoor or outdoor LiDAR-IMU mapping and localization. Starts
                 SLAM mapping; map_path:=old.pcd is optional for incremental
                 updates; map_output_dir is required. Search with the
                 /<ns>/area_search action using coordinate_mode:=COORDINATE_ENU.
network_nav      Indoor map navigation. PCD mode reads optimized_map.pcd and
                 reuses map.yaml when present, otherwise derives a temporary
                 2D planning grid; grid mode reads map.yaml.
                 map_source:=pcd|grid selects the localization source.
                 tomogram_path:=site_go2.pickle selects PCT layered planning
                 with PCD localization and an explicit goal height for upper floors.

`lidar_mapping` starts the LiDAR SLAM and area-search stack. `network_nav`
starts map_server, planner_server and net_navigator without straight_planner.
--describe-mode prints selected components, lifecycle nodes, action ownership
and blockers without ROS, installed packages, device access or motion.

Normal GPS-mode startup requires setup_go2w.sh, hardware dependencies and
GO2W_NET_IFACE. MQTT is optional. The physical driver sends BalanceStand at
startup; navigation tasks are dispatched separately.
HELP
            exit 0
            ;;
        --describe-mode) describe=true ;;
        --full-stack) full_stack=true ;;
        nav_mode:=*) mode="${argument#nav_mode:=}"; launch_args+=("$argument") ;;
        robot_namespace:=*) namespace="${argument#robot_namespace:=}"; launch_args+=("$argument") ;;
        use_go2w_driver:=*|use_mid360:=*|use_mavros:=*|fcu_url:=*) hardware_args+=("$argument"); launch_args+=("$argument") ;;
        use_rtsp_camera:=*|use_camera_preview:=*|camera_params_file:=*) hardware_args+=("$argument") ;;
        enable_lio_velocity_aiding:=*) hardware_lio_override=true; hardware_args+=("$argument") ;;
        use_gps_lio_cloud:=*) gps_cloud_override=true; launch_args+=("$argument") ;;
        params_file:=*) hardware_args+=("$argument"); launch_args+=("$argument") ;;
        describe_mode:=true) describe=true; launch_args+=("$argument") ;;
        *) launch_args+=("$argument") ;;
    esac
done

# Reject misplaced switches rather than silently dropping them.
if [[ "$hardware_lio_override" == true && ( "$full_stack" == true || "$describe" == true ) ]]; then
    echo 'enable_lio_velocity_aiding is hardware-only; use use_gps_lio_cloud for navigation.' >&2
    exit 2
fi
if [[ "$gps_cloud_override" == true && "$full_stack" == false && "$describe" == false ]]; then
    echo 'use_gps_lio_cloud is navigation-only; use --full-stack or configure Operator.' >&2
    exit 2
fi

# Append the effective namespace so inspection and actual launch agree.
launch_args+=("robot_namespace:=$namespace")
contract="$workspace/src/robot_launch/robot_launch/bringup/real_modes.py"
if [[ "$describe" == true ]]; then
    exec python3 "$contract" "${launch_args[@]}"
fi
if [[ "$full_stack" == true ]]; then
    python3 "$contract" --check "${launch_args[@]}"
fi

# ROS/colcon generated setup files read optional variables without defaults.
# Keep nounset off only while sourcing them; restore it for launcher logic.
set +u
source "$workspace/setup_go2w.sh"
[[ -r "$workspace/install/local_setup.bash" ]] || {
    echo "Missing workspace install; build outdoor_nav first." >&2
    exit 1
}
source "$workspace/install/local_setup.bash"
set -u

if [[ "$full_stack" == true ]]; then
    echo "[real robot] outdoor_nav=$workspace namespace=${namespace} mode=${mode} domain=${ROS_DOMAIN_ID:-0}"
    exec ros2 launch robot_launch real.launch.py "${launch_args[@]}"
fi
echo "[real hardware] outdoor_nav=$workspace namespace=${namespace} domain=${ROS_DOMAIN_ID:-0}"
if [[ -n "${CAMERA_PARAMS_FILE:-}" ]]; then
    camera_arg_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == camera_params_file:=* ]]; then camera_arg_present=true; fi
    done
    if [[ "$camera_arg_present" == false ]]; then
        hardware_args+=("camera_params_file:=$CAMERA_PARAMS_FILE")
    fi
fi
if [[ -n "${USE_RTSP_CAMERA:-}" ]]; then
    camera_switch_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == use_rtsp_camera:=* ]]; then camera_switch_present=true; fi
    done
    if [[ "$camera_switch_present" == false ]]; then
        hardware_args+=("use_rtsp_camera:=$USE_RTSP_CAMERA")
    fi
fi
if [[ -n "${MAVROS_FCU_URL:-}" ]]; then
    fcu_arg_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == fcu_url:=* ]]; then fcu_arg_present=true; fi
    done
    if [[ "$fcu_arg_present" == false ]]; then
        hardware_args+=("fcu_url:=$MAVROS_FCU_URL")
    fi
fi
exec ros2 launch robot_launch hardware.launch.py "robot_namespace:=$namespace" "${hardware_args[@]}"
