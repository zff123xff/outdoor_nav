#!/usr/bin/env bash
# Hardware-only entry. This is the single owner of hardware environment setup.
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
namespace="${NAMESPACE:-robot_1}"
describe=false
launch_args=()
hardware_args=()
nav_only_args=()
hardware_only_args=()
cli_args=()

for argument in "$@"; do
    case "$argument" in
        -h|--help)
            cat <<'HELP'
Usage: bash launch_real.sh [robot_namespace:=robot_1]
       bash launch_real.sh [use_mavros:=true|false] [fcu_url:=/dev/ttyACM0:230400]
       bash launch_real.sh [use_rtsp_camera:=true|false] [use_camera_preview:=true|false]
                           [camera_params_file:=/path/to/camera.yaml]
       bash launch_real.sh [--debug]
       bash launch_real.sh --describe-mode [nav_mode:=...]

Default startup runs Go2-W, MID360, MAVROS, auxiliary FAST-LIO and RTSP camera.
Use enable_lio_velocity_aiding:=false to disable auxiliary LIO.
params_file:=... supplies shared physical mounts.
The hardware-only launcher never starts navigation or Operator.
--debug is forwarded to the ROS 2 launch CLI.
HELP
            exit 0
            ;;
        --describe-mode) describe=true ;;
        --debug) cli_args+=("$argument") ;;
        --full-stack) echo 'The full-stack option has been removed. Start hardware and navigation separately.' >&2; exit 2 ;;
        nav_mode:=*) nav_only_args+=("$argument"); launch_args+=("$argument") ;;
        robot_namespace:=*) namespace="${argument#robot_namespace:=}"; launch_args+=("$argument") ;;
        use_go2w_driver:=*|use_mid360:=*|use_mavros:=*|fcu_url:=*) hardware_args+=("$argument"); hardware_only_args+=("$argument") ;;
        use_rtsp_camera:=*|use_camera_preview:=*|camera_params_file:=*) hardware_args+=("$argument"); hardware_only_args+=("$argument") ;;
        enable_lio_velocity_aiding:=*) hardware_only_args+=("$argument"); hardware_args+=("$argument") ;;
        use_gps_lio_cloud:=*) nav_only_args+=("$argument"); launch_args+=("$argument") ;;
        params_file:=*) hardware_args+=("$argument"); launch_args+=("$argument") ;;
        describe_mode:=true) describe=true; launch_args+=("$argument") ;;
        *) nav_only_args+=("$argument"); launch_args+=("$argument") ;;
    esac
done

if [[ "$describe" == true ]]; then
    if (( ${#hardware_only_args[@]} || ${#cli_args[@]} )); then
        echo "Hardware/CLI arguments are not accepted for navigation description." >&2
        exit 2
    fi
    exec python3 "$workspace/src/robot_launch/robot_launch/bringup/real_modes.py" \
        "${launch_args[@]}" "robot_namespace:=$namespace"
fi
if (( ${#nav_only_args[@]} )); then
    echo "Navigation-only arguments must go to real.launch.py or Operator: ${nav_only_args[*]}" >&2
    exit 2
fi

# Resolve environment paths in one place so manual and systemd startup are identical.
ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
unitree_setup="${UNITREE_SETUP:-$HOME/ww/3rd/unitree_ros2/cyclonedds_ws/install/local_setup.bash}"
for setup_file in "$ros_setup" "$unitree_setup"; do
    if [[ ! -r "$setup_file" ]]; then
        echo "Required setup file is missing or unreadable: $setup_file" >&2
        exit 1
    fi
done

# ROS/colcon setup scripts may reference optional variables under nounset.
set +u
source "$ros_setup"
source "$unitree_setup"
source "$workspace/setup_go2w.sh"
if [[ ! -r "$workspace/install/local_setup.bash" ]]; then
    echo "Missing workspace install; build outdoor_nav first." >&2
    exit 1
fi
source "$workspace/install/local_setup.bash"
set -u

echo "[real hardware] outdoor_nav=$workspace namespace=$namespace domain=${ROS_DOMAIN_ID:-0}"
echo "[real hardware] ROS_SETUP=$ros_setup"
echo "[real hardware] UNITREE_SETUP=$unitree_setup"
echo "[real hardware] DDS interface=${GO2W_NET_IFACE:-unset} Go2-W available=${GO2W_DDS_AVAILABLE:-false}"

# Only the Go2-W driver needs the physical robot link. Do not launch it with
# a missing/unready link (including explicit true), and keep all other sensors.
if [[ "${GO2W_DDS_AVAILABLE:-false}" != true ]]; then
    filtered_hardware_args=()
    for arg in "${hardware_args[@]}"; do
        [[ "$arg" == use_go2w_driver:=* ]] || filtered_hardware_args+=("$arg")
    done
    hardware_args=("${filtered_hardware_args[@]}" use_go2w_driver:=false)
    echo "[real hardware] Go2-W unavailable; starting remaining hardware without Go2-W driver" >&2
fi

# Keep the LIO velocity output armed in hardware mode. The bridge service
# is retried while hardware runs; it only arms publication and does not bypass
# per-sample LIO validation. A later watchdog disarm is therefore retried too.
if [[ "${ENABLE_LIO_VELOCITY_AUTOSTART:-true}" == "true" ]]; then
    (
        while true; do
            if ros2 service call "/${namespace}/lio_velocity/enable" std_srvs/srv/SetBool "{data: true}" 2>&1 | grep -q 'success=True'; then
                sleep 2
            else
                sleep 2
            fi
        done
    ) &
    echo "[real hardware] LIO velocity output auto-arm retry enabled"
fi

if [[ -n "${CAMERA_PARAMS_FILE:-}" ]]; then
    camera_arg_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == camera_params_file:=* ]]; then camera_arg_present=true; fi
    done
    if [[ "$camera_arg_present" == false ]]; then hardware_args+=("camera_params_file:=$CAMERA_PARAMS_FILE"); fi
fi
if [[ -n "${USE_RTSP_CAMERA:-}" ]]; then
    camera_switch_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == use_rtsp_camera:=* ]]; then camera_switch_present=true; fi
    done
    if [[ "$camera_switch_present" == false ]]; then hardware_args+=("use_rtsp_camera:=$USE_RTSP_CAMERA"); fi
fi
if [[ -n "${MAVROS_FCU_URL:-}" ]]; then
    fcu_arg_present=false
    for argument in "${hardware_args[@]}"; do
        if [[ "$argument" == fcu_url:=* ]]; then fcu_arg_present=true; fi
    done
    if [[ "$fcu_arg_present" == false ]]; then hardware_args+=("fcu_url:=$MAVROS_FCU_URL"); fi
fi

exec ros2 launch robot_launch hardware.launch.py \
    "robot_namespace:=$namespace" "${hardware_args[@]}" "${cli_args[@]}"
