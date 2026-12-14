#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/.." && pwd)"
NAMESPACE="${ROBOT_NAMESPACE:-robot_1}"
OUTPUT="${HOME}/slam_debug_data"

usage() {
  cat <<'EOF'
Record diagnostics from an already-running namespaced SLAM/navigation graph.

Usage:
  record_mapping_diagnostics.sh [--namespace NAME] [--output DIRECTORY]

This script only subscribes to live topics with rosbag2. It does not start
drivers, SLAM, Nav2, or any motion controller, and it preserves ROS/DDS settings.
EOF
}

while (($#)); do
  case "$1" in
    --namespace)
      (($# >= 2)) || { usage >&2; exit 2; }
      NAMESPACE="${2#/}"
      NAMESPACE="${NAMESPACE%/}"
      shift 2
      ;;
    --output)
      (($# >= 2)) || { usage >&2; exit 2; }
      OUTPUT="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      usage >&2
      exit 2
      ;;
  esac
done

[[ -n "$NAMESPACE" ]] || { echo "namespace must not be empty" >&2; exit 2; }
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
if [[ -f "$WS/install/local_setup.bash" ]]; then
  source "$WS/install/local_setup.bash"
else
  echo "workspace is not built: $WS/install/local_setup.bash is missing" >&2
  exit 2
fi

OUTPUT="${OUTPUT/#\~/$HOME}"
stamp="$(date +%Y%m%d_%H%M%S)"
SESSION="$OUTPUT/map_diagnostics_$stamp"
mkdir -p "$SESSION/meta" "$SESSION/log"

topics_file="$SESSION/meta/topics_at_start.txt"
if ! timeout 10 ros2 topic list --no-daemon --spin-time 5 > "$topics_file"; then
  echo "ROS graph discovery failed; see $topics_file" >&2
  exit 1
fi

required_topics=(
  "/$NAMESPACE/livox/lidar"
  "/$NAMESPACE/livox/imu"
  "/$NAMESPACE/Odometry"
  "/$NAMESPACE/cloud_registered_body"
  "/$NAMESPACE/slam/occupancy_grid"
  "/tf"
  "/tf_static"
)
optional_topics=(
  "/$NAMESPACE/cloud_registered"
  "/$NAMESPACE/path"
  "/$NAMESPACE/slam/map_pose"
  "/$NAMESPACE/slam/occupancy_grid_diagnostics"
  "/$NAMESPACE/slam/occupancy_grid_ray_diagnostics"
  "/$NAMESPACE/slam/backend_diagnostics"
  "/$NAMESPACE/slam/static_map_diagnostics"
  "/$NAMESPACE/map_to_odom"
  "/$NAMESPACE/backend_status"
  "/$NAMESPACE/local_costmap/costmap"
  "/parameter_events"
)

contains_topic() {
  rg -Fxq -- "$1" "$topics_file"
}
for topic in "${required_topics[@]}"; do
  if ! contains_topic "$topic"; then
    echo "required live mapping topic is missing: $topic" >&2
    echo "No bag was started. Check namespace, ROS_DOMAIN_ID, and the running mapping launch." >&2
    exit 1
  fi
done

for topic in "/$NAMESPACE/livox/lidar" "/$NAMESPACE/livox/imu" \
             "/$NAMESPACE/Odometry" "/$NAMESPACE/cloud_registered_body" \
             "/$NAMESPACE/slam/occupancy_grid"; do
  if ! timeout 10 ros2 topic echo --no-daemon --once --qos-profile sensor_data \
      --field header "$topic" > /dev/null 2>&1; then
    echo "topic is discoverable but no actual message was received: $topic" >&2
    echo "No bag was started. Check ROS transport, publisher health, and the target's ROS domain." >&2
    exit 1
  fi
done

topics=("${required_topics[@]}")
for topic in "${optional_topics[@]}"; do
  if contains_topic "$topic"; then topics+=("$topic"); fi
done

diagnostic_nodes=("/$NAMESPACE/slam_occupancy_grid" "/$NAMESPACE/lio_backend")
diagnostics_to_restore=()
restore_diagnostics() {
  local entry node state
  for entry in "${diagnostics_to_restore[@]}"; do
    IFS='|' read -r node state <<< "$entry"
    timeout 5 ros2 param set "$node" diagnostics_enabled "$state" \
      >> "$SESSION/log/diagnostics_param.log" 2>&1 || true
  done
}
trap restore_diagnostics EXIT

for node in "${diagnostic_nodes[@]}"; do
  if param_state="$(timeout 5 ros2 param get "$node" diagnostics_enabled 2>/dev/null)"; then
    old_state="${param_state##* }"
    if [[ "$old_state" == "False" || "$old_state" == "false" ]]; then
      if timeout 5 ros2 param set "$node" diagnostics_enabled true \
          >> "$SESSION/log/diagnostics_param.log" 2>&1; then
        diagnostics_to_restore+=("$node|$old_state")
      else
        echo "warning: could not enable diagnostics on $node; recording available topics" >&2
      fi
    fi
  else
    echo "warning: $node has no diagnostics_enabled parameter; recording available topics" >&2
  fi
done

{
  echo "session: $SESSION"
  echo "namespace: $NAMESPACE"
  echo "ros_domain_id: ${ROS_DOMAIN_ID-<unset>}"
  echo "rmw_implementation: ${RMW_IMPLEMENTATION-<unset>}"
  echo "fastdds_profile: ${FASTRTPS_DEFAULT_PROFILES_FILE-<unset>}"
  echo "started: $(date --iso-8601=seconds)"
  echo "topics:"
  printf '  %s\n' "${topics[@]}"
} | tee "$SESSION/README.txt"

echo "Recording to $SESSION/bag; press Ctrl+C to stop and flush the bag."
ros2 bag record --storage sqlite3 --output "$SESSION/bag" "${topics[@]}"
