#!/usr/bin/env bash
set -uo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/.." && pwd)"
NAMESPACE="${ROBOT_NAMESPACE:-robot_1}"
MAP_OUTPUT_DIR=""
LOG_DIR="${FASTLIO_EXIT_LOG_DIR:-$HOME/fastlio_exit_logs}"
PARAMS_FILE=""

usage() {
  cat <<'EOF'
Run the map_editor LiDAR mapping launch and persist its child-process exit record.
The ROS launch handler records FAST-LIO's return code and terminating signal.

  record_fastlio_exit.sh --map-output-dir DIR [--namespace NS]
                         [--params-file FILE] [--log-dir DIR]

Drivers remain externally managed, as they are when map_editor starts mapping.
Keep the terminal open while mapping; Ctrl+C stops the launch and records its exit.
EOF
}

while (($#)); do
  case "$1" in
    --map-output-dir) (($# >= 2)) || { usage >&2; exit 2; }; MAP_OUTPUT_DIR="$2"; shift 2 ;;
    --namespace) (($# >= 2)) || { usage >&2; exit 2; }; NAMESPACE="${2#/}"; NAMESPACE="${NAMESPACE%/}"; shift 2 ;;
    --params-file) (($# >= 2)) || { usage >&2; exit 2; }; PARAMS_FILE="$2"; shift 2 ;;
    --log-dir) (($# >= 2)) || { usage >&2; exit 2; }; LOG_DIR="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -z "$MAP_OUTPUT_DIR" ]]; then
  echo "--map-output-dir is required" >&2
  usage >&2
  exit 2
fi
if [[ ! "$NAMESPACE" =~ ^[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$ ]]; then
  echo "invalid ROS namespace: $NAMESPACE" >&2
  exit 2
fi

ROS_HELPER="${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
if [[ -f "$ROS_HELPER" ]]; then
  # Preserve the caller's ROS_DOMAIN_ID and DDS configuration.
  source "$ROS_HELPER"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
else
  echo "ROS setup is missing: $ROS_HELPER or /opt/ros/humble/setup.bash" >&2
  exit 2
fi

if [[ -f "$WS/install/local_setup.bash" ]]; then
  source "$WS/install/local_setup.bash"
elif [[ -f "$WS/install_nx/local_setup.bash" ]]; then
  source "$WS/install_nx/local_setup.bash"
else
  echo "workspace overlay is missing under $WS/install or $WS/install_nx" >&2
  exit 2
fi

mkdir -p "$LOG_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="$LOG_DIR/fastlio_mapping_${NAMESPACE//\//_}_$STAMP.log"
SUMMARY_FILE="${LOG_FILE%.log}.exit.txt"
ARGS=(launch robot_launch real.launch.py
  nav_mode:=lidar_mapping
  "robot_namespace:=$NAMESPACE"
  use_sim_time:=false
  use_go2w_driver:=false
  use_mid360:=false
  use_foxglove:=false
  enable_area_search:=false
  pcd_only:=true
  "map_output_dir:=$MAP_OUTPUT_DIR")
if [[ -n "$PARAMS_FILE" ]]; then
  ARGS+=("params_file:=$PARAMS_FILE")
fi

{
  echo "started_local=$(date --iso-8601=seconds)"
  echo "workspace=$WS"
  echo "namespace=$NAMESPACE"
  echo "map_output_dir=$MAP_OUTPUT_DIR"
  echo "ros_domain_id=${ROS_DOMAIN_ID-<unset>}"
  echo "rmw_implementation=${RMW_IMPLEMENTATION-<unset>}"
  echo "fastdds_profile=${FASTRTPS_DEFAULT_PROFILES_FILE-<unset>}"
  echo "command=ros2 ${ARGS[*]}"
} > "$SUMMARY_FILE"

echo "FAST-LIO exit log: $LOG_FILE"
echo "Exit summary: $SUMMARY_FILE"
set +e
ros2 "${ARGS[@]}" 2>&1 | tee "$LOG_FILE"
LAUNCH_RC=${PIPESTATUS[0]}
set -e

{
  echo "finished_local=$(date --iso-8601=seconds)"
  echo "ros2_launch_shell_return_code=$LAUNCH_RC"
  echo "fastlio_process_exit_record:"
  if ! rg 'PROCESS_EXIT name=fastlio_mapping ' "$LOG_FILE"; then
    echo "MISSING: launch did not emit a FAST-LIO PROCESS_EXIT record; inspect the full log and core/kernel records."
  fi
} >> "$SUMMARY_FILE"

echo "Exit summary saved: $SUMMARY_FILE"
exit "$LAUNCH_RC"
