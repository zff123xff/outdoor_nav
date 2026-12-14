#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ROOT="${HOME}/slam_debug_data"
NAMESPACE="${ROBOT_NAMESPACE:-}"
SESSION=""

usage() {
  cat <<'EOF'
Capture an already-running mapping session. This script does not launch nodes
or send motion commands.

  mapping_diagnostics.sh start [--namespace NS] [--output DIR]
  mapping_diagnostics.sh mark STAGE [--session DIR]
  mapping_diagnostics.sh status [--session DIR]
  mapping_diagnostics.sh stop [--session DIR]

STAGE: stationary | slow_straight | fast_straight | slow_rotate | fast_rotate |
       normal_gait | stopped | loop_closure | save_map
EOF
}

source_ros() {
  local ros_helper="${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
  local workspace_setup=""
  if [[ -f "$WS/deploy/nx/env.sh" && -f "$WS/deploy/nx/config.env" && \
        -f "$WS/install_nx/local_setup.bash" ]]; then
    source "$WS/deploy/nx/env.sh"
    workspace_setup="$WS/install_nx/local_setup.bash"
  else
    if [[ -f "$ros_helper" ]]; then
      source "$ros_helper"
    elif [[ -f /opt/ros/humble/setup.bash ]]; then
      source /opt/ros/humble/setup.bash
    else
      echo "ROS setup is missing: expected $ros_helper or /opt/ros/humble/setup.bash" >&2
      exit 2
    fi
    if [[ -f "$WS/install_nx/local_setup.bash" ]]; then
      workspace_setup="$WS/install_nx/local_setup.bash"
    elif [[ -f "$WS/install/local_setup.bash" ]]; then
      workspace_setup="$WS/install/local_setup.bash"
    else
      echo "workspace overlay is missing under $WS/install_nx or $WS/install" >&2
      exit 2
    fi
  fi
  source "$workspace_setup"
}

parse_options() {
  while (($#)); do
    case "$1" in
      --namespace) (($# >= 2)) || { usage >&2; exit 2; }; NAMESPACE="${2#/}"; NAMESPACE="${NAMESPACE%/}"; shift 2 ;;
      --output) (($# >= 2)) || { usage >&2; exit 2; }; ROOT="$2"; shift 2 ;;
      --session) (($# >= 2)) || { usage >&2; exit 2; }; SESSION="$2"; shift 2 ;;
      -h|--help) usage; exit 0 ;;
      *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
  done
}

session_from_pointer() {
  if [[ -z "$SESSION" ]]; then
    [[ -f "$ROOT/current_session" ]] || { echo "no active session; use --session DIR" >&2; exit 2; }
    IFS= read -r SESSION < "$ROOT/current_session"
  fi
  [[ -d "$SESSION" ]] || { echo "session directory not found: $SESSION" >&2; exit 2; }
}

discover_namespace() {
  local topic
  while IFS= read -r topic; do
    if [[ "$topic" =~ ^/(.+)/livox/lidar$ ]]; then NAMESPACE="${BASH_REMATCH[1]}"; return 0; fi
    if [[ "$topic" == /livox/lidar ]]; then NAMESPACE=""; return 0; fi
  done < "$SESSION/meta/topics_at_start.txt"
  echo "could not infer namespace from a live Livox topic; pass --namespace" >&2
  exit 2
}

select_topics() {
  local prefix="" topic
  topic_present() { grep -Fxq -- "$1" "$SESSION/meta/topics_at_start.txt"; }
  [[ -n "$NAMESPACE" ]] && prefix="/$NAMESPACE"
  local -a wanted=(
    "$prefix/livox/lidar" "$prefix/livox/imu" "$prefix/Odometry"
    "$prefix/cloud_registered_body" "$prefix/cloud_registered" "$prefix/odom"
    "$prefix/map_to_odom" "$prefix/slam/occupancy_grid" "$prefix/slam/map_pose"
    "$prefix/slam/occupancy_grid_diagnostics" "$prefix/slam/occupancy_grid_ray_diagnostics"
    "$prefix/slam/backend_diagnostics" "$prefix/slam/static_map_diagnostics"
    "$prefix/slam/map_editor_diagnostics" "$prefix/slam_debug/stage" "$prefix/backend_status"
    "$prefix/cmd_vel" "$prefix/cmd_vel_nav" "$prefix/cmd_vel_nav_raw" "$prefix/cmd_vel_nav_safe"
    "$prefix/map" /lf/sportmodestate /tf /tf_static
  )
  local -a required=("$prefix/livox/lidar" "$prefix/livox/imu" "$prefix/Odometry"
    "$prefix/cloud_registered_body" "$prefix/slam/occupancy_grid" "$prefix/odom" /tf /tf_static)
  for topic in "${required[@]}"; do
    topic_present "$topic" || {
      echo "required topic missing: $topic" >&2; exit 1;
    }
  done
  TOPICS=()
  for topic in "${wanted[@]}"; do
    topic_present "$topic" && TOPICS+=("$topic")
  done
  for topic in "$prefix/livox/lidar" "$prefix/livox/imu" "$prefix/Odometry" \
               "$prefix/cloud_registered_body" "$prefix/slam/occupancy_grid" "$prefix/odom"; do
    timeout 10 ros2 topic echo --no-daemon --once --qos-profile sensor_data --field header \
      "$topic" > /dev/null 2>&1 || { echo "no message received on $topic" >&2; exit 1; }
  done
}

write_qos() {
  local topic
  : > "$SESSION/meta/bag_qos_overrides.yaml"
  for topic in "${TOPICS[@]}"; do
    case "$topic" in
      */livox/lidar|*/livox/imu|*/Odometry|*/cloud_registered_body|*/cloud_registered)
        printf '"%s":\n  history: keep_last\n  depth: 20\n  reliability: best_effort\n  durability: volatile\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
      /lf/sportmodestate)
        printf '"%s":\n  history: keep_last\n  depth: 20\n  reliability: best_effort\n  durability: volatile\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
      /tf_static)
        printf '"%s":\n  history: keep_last\n  depth: 100\n  reliability: reliable\n  durability: transient_local\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
      */slam/occupancy_grid|*/map)
        printf '"%s":\n  history: keep_last\n  depth: 1\n  reliability: reliable\n  durability: transient_local\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
      /tf)
        printf '"%s":\n  history: keep_last\n  depth: 100\n  reliability: reliable\n  durability: volatile\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
      *) printf '"%s":\n  history: keep_last\n  depth: 50\n  reliability: reliable\n  durability: volatile\n' "$topic" >> "$SESSION/meta/bag_qos_overrides.yaml" ;;
    esac
  done
}

snapshot() {
  local node f node_prefix
  node_prefix=""
  [[ -z "$NAMESPACE" ]] || node_prefix="/$NAMESPACE"
  {
    echo "namespace=$NAMESPACE"
    echo "started_local=$(date --iso-8601=seconds)"
    echo "ros_domain_id=${ROS_DOMAIN_ID-<unset>}"
    echo "rmw_implementation=${RMW_IMPLEMENTATION-<unset>}"
    echo "fastdds_profile=${FASTRTPS_DEFAULT_PROFILES_FILE-<unset>}"
    echo "host=$(hostname)"
    echo "kernel=$(uname -a)"
    df -h "$SESSION"
  } > "$SESSION/meta/environment.txt"
  timeout 10 ros2 node list --no-daemon > "$SESSION/meta/nodes_at_start.txt" 2>&1 || true
  timeout 10 ros2 topic list --no-daemon --spin-time 5 > "$SESSION/meta/topics_at_start.txt" 2>&1 || true
  {
    echo "workspace_commit=$(git -C "$WS" rev-parse HEAD 2>/dev/null || echo unavailable)"
    echo "workspace_status:"; git -C "$WS" status --short 2>/dev/null || true
    echo "workspace_diff_stat:"; git -C "$WS" diff --stat 2>/dev/null || true
    local fastlio="$WS/src/external_pkg/slam/LIO/FAST_LIO"
    echo "fast_lio_commit=$(git -C "$fastlio" rev-parse HEAD 2>/dev/null || echo unavailable)"
    echo "fast_lio_status:"; git -C "$fastlio" status --short 2>/dev/null || true
    echo "fast_lio_diff_stat:"; git -C "$fastlio" diff --stat 2>/dev/null || true
  } > "$SESSION/meta/git_state.txt"
  for node in "$node_prefix/fast_lio" "$node_prefix/lio_backend" \
              "$node_prefix/slam_occupancy_grid" "$node_prefix/nav2_input_bridge" "$node_prefix/map_editor"; do
    timeout 10 ros2 param dump "$node" > "$SESSION/meta/params_${node##*/}.yaml" \
      2> "$SESSION/log/params_${node##*/}.err" || true
  done
  for topic in "${TOPICS[@]}"; do
    timeout 8 ros2 topic info --verbose "$topic" >> "$SESSION/meta/qos_endpoints.txt" 2>&1 || true
  done
  for f in "$WS/src/external_pkg/slam/LIO/FAST_LIO/config/mid360.yaml" \
           "$WS/src/robot_launch/config/go2w_nav2.yaml"; do
    [[ -f "$f" ]] && cp -a "$f" "$SESSION/meta/"
  done
  printf 'selected_topic_count=%d\nnominal_rates=lidar:10Hz,imu:100-200Hz,clouds:10Hz,grid:10Hz\n' \
    "${#TOPICS[@]}" >> "$SESSION/meta/environment.txt"
}

enable_diagnostics() {
  local node state old node_prefix
  node_prefix=""
  [[ -z "$NAMESPACE" ]] || node_prefix="/$NAMESPACE"
  : > "$SESSION/meta/diagnostic_params.tsv"
  for node in "$node_prefix/fast_lio" "$node_prefix/lio_backend" \
              "$node_prefix/slam_occupancy_grid" "$node_prefix/map_editor"; do
    if state="$(timeout 6 ros2 param get "$node" diagnostics_enabled 2>/dev/null)"; then
      old="${state##* }"; old="${old,,}"
      if [[ "$old" == true || "$old" == false ]]; then
        printf '%s\t%s\n' "$node" "$old" >> "$SESSION/meta/diagnostic_params.tsv"
        [[ "$old" == true ]] || timeout 6 ros2 param set "$node" diagnostics_enabled true \
          >> "$SESSION/log/diagnostics_param.log" 2>&1 || true
      fi
    else
      echo "diagnostics_enabled unavailable: $node" >> "$SESSION/log/diagnostics_param.log"
    fi
  done
}

start_capture() {
  parse_options "$@"
  source_ros
  ROOT="${ROOT/#\~/$HOME}"
  mkdir -p "$ROOT"
  local stamp="$(date +%Y%m%d_%H%M%S)"
  SESSION="$ROOT/map_diagnostics_$stamp"
  mkdir -p "$SESSION"/{bag,csv,meta,log,final_map,analysis}
  touch "$SESSION/meta/test_stages.jsonl"
  timeout 10 ros2 topic list --no-daemon --spin-time 5 > "$SESSION/meta/topics_at_start.txt" || {
    echo "ROS graph discovery failed; see $SESSION/meta/topics_at_start.txt" >&2; exit 1;
  }
  [[ -n "$NAMESPACE" ]] || discover_namespace
  select_topics
  write_qos
  snapshot
  enable_diagnostics
  printf '%s\n' "$SESSION" > "$ROOT/current_session"
  printf 'session\t%s\nnamespace\t%s\n' "$SESSION" "$NAMESPACE" > "$SESSION/meta/runtime_state.tsv"
  nohup ros2 bag record --storage sqlite3 --output "$SESSION/bag" \
      --qos-profile-overrides-path "$SESSION/meta/bag_qos_overrides.yaml" \
      "${TOPICS[@]}" > "$SESSION/log/rosbag_record.log" 2>&1 </dev/null &
  local bag_pid=$!
  nohup ros2 run slam_debug_recorder slam_debug_recorder --ros-args \
      -p "output_dir:=$SESSION/csv" -p "namespace:=$NAMESPACE" \
      -p flush_each_row:=false -p flush_interval_s:=1.0 \
      > "$SESSION/log/recorder.log" 2>&1 </dev/null &
  local recorder_pid=$!
  printf 'bag_pid\t%s\nrecorder_pid\t%s\n' "$bag_pid" "$recorder_pid" >> "$SESSION/meta/runtime_state.tsv"
  sleep 2
  kill -0 "$bag_pid" 2>/dev/null || { echo "rosbag2 stopped during startup; inspect its log" >&2; exit 1; }
  kill -0 "$recorder_pid" 2>/dev/null || { echo "recorder stopped during startup; inspect its log" >&2; exit 1; }
  printf 'capture active: %s\nstop: %s stop\n' "$SESSION" "$0"
}

read_state() {
  session_from_pointer
  source_ros
  NAMESPACE=""; BAG_PID=""; RECORDER_PID=""
  local key value
  while IFS=$'\t' read -r key value; do
    case "$key" in namespace) NAMESPACE="$value" ;; bag_pid) BAG_PID="$value" ;; recorder_pid) RECORDER_PID="$value" ;; esac
  done < "$SESSION/meta/runtime_state.tsv"
}

mark_stage() {
  local stage="${1:-}"; shift || true
  case "$stage" in stationary|slow_straight|fast_straight|slow_rotate|fast_rotate|normal_gait|stopped|loop_closure|save_map) ;;
    *) echo "invalid stage: $stage" >&2; usage >&2; exit 2 ;;
  esac
  parse_options "$@"
  session_from_pointer
  source_ros
  local key value
  while IFS=$'\t' read -r key value; do [[ "$key" == namespace ]] && NAMESPACE="$value"; done < "$SESSION/meta/runtime_state.tsv"
  local wall_ns mono_ns payload topic
  wall_ns="$(date +%s%N)"; mono_ns="$(python3 -c 'import time; print(time.monotonic_ns())')"
  topic="/${NAMESPACE:+$NAMESPACE/}slam_debug/stage"
  payload="$(printf '{\"stage\":\"%s\",\"operator_wall_time_ns\":%s,\"operator_monotonic_time_ns\":%s}' "$stage" "$wall_ns" "$mono_ns")"
  timeout 8 ros2 topic pub --once "$topic" std_msgs/msg/String "{data: '$payload'}" \
    > "$SESSION/log/stage_${wall_ns}.log" 2>&1
  printf '%s\n' "$payload" >> "$SESSION/meta/test_stages.jsonl"
  printf 'marked %s at wall_ns=%s monotonic_ns=%s\n' "$stage" "$wall_ns" "$mono_ns"
}

stop_capture() {
  parse_options "$@"
  read_state
  local pid node value waited
  for pid in "$BAG_PID" "$RECORDER_PID"; do
    [[ -n "$pid" ]] || continue
    kill -INT "$pid" 2>/dev/null || true
    waited=0
    while kill -0 "$pid" 2>/dev/null && ((waited < 45)); do sleep 1; ((waited+=1)); done
    kill -0 "$pid" 2>/dev/null && kill -TERM "$pid" 2>/dev/null || true
  done
  while IFS=$'\t' read -r node value; do
    [[ "$value" == true || "$value" == false ]] || continue
    timeout 6 ros2 param set "$node" diagnostics_enabled "$value" \
      >> "$SESSION/log/diagnostics_param.log" 2>&1 || true
  done < "$SESSION/meta/diagnostic_params.tsv"
  local param_line map_output latest
  local node_prefix=""
  [[ -z "$NAMESPACE" ]] || node_prefix="/$NAMESPACE"
  param_line="$(timeout 6 ros2 param get "$node_prefix/lio_backend" output_dir 2>/dev/null || true)"
  map_output="${param_line#*value is: }"
  if [[ -d "$map_output" ]]; then
    latest="$(find "$map_output" -mindepth 1 -maxdepth 1 -type d -name 'map_*' -printf '%T@ %p\n' 2>/dev/null | sort -nr | head -n 1 | cut -d' ' -f2-)"
    [[ -z "$latest" ]] || cp -a "$latest" "$SESSION/final_map/"
  fi
  timeout 20 ros2 bag info "$SESSION/bag" > "$SESSION/meta/bag_info.txt" 2>&1 || true
  du -sh "$SESSION/bag" "$SESSION/csv" > "$SESSION/meta/storage_size.txt" 2>&1 || true
  grep -Ein 'lost|drop|duration|message count|topic information' \
    "$SESSION/log/rosbag_record.log" "$SESSION/meta/bag_info.txt" \
    > "$SESSION/meta/bag_loss_review.txt" || true
  echo "stopped and flushed: $SESSION"
  echo "bag: $SESSION/bag"
  echo "diagnostics: $SESSION/csv"
  echo "saved map: $SESSION/final_map"
}

status_capture() {
  parse_options "$@"; session_from_pointer
  local key value bag="" recorder=""
  while IFS=$'\t' read -r key value; do case "$key" in bag_pid) bag="$value" ;; recorder_pid) recorder="$value" ;; esac; done < "$SESSION/meta/runtime_state.tsv"
  printf 'session: %s\n' "$SESSION"
  for key in "bag:$bag" "recorder:$recorder"; do
    local pid="${key#*:}" name="${key%%:*}"
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then echo "$name: running ($pid)"; else echo "$name: stopped"; fi
  done
}

command="${1:-start}"; [[ $# -eq 0 ]] || shift
case "$command" in
  start) start_capture "$@" ;;
  mark) mark_stage "$@" ;;
  status) status_capture "$@" ;;
  stop) stop_capture "$@" ;;
  -h|--help) usage ;;
  *) echo "unknown command: $command" >&2; usage >&2; exit 2 ;;
esac
