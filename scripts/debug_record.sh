#!/usr/bin/env bash
# Task 8 data-debug recording script.
#
# One command starts the minimal SLAM chain (Livox MID-360 + FAST-LIO +
# slam_debug_recorder) plus a full rosbag/CSV recording session, and stops it
# in the safe order. Navigation, controllers and other perception nodes are
# intentionally NOT started; see docs/debug_record.md.
#
# Usage:
#   ./debug_record.sh start --purpose empty_lab_straight
#   ./debug_record.sh stop
#   ./debug_record.sh status
#
# Stop with `stop` or Ctrl+C only. Never kill -9 a recording session: the bag
# and the CSVs would lose their tail. The script itself never uses SIGKILL.

set -uo pipefail

SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(cd "$(dirname "$SCRIPT_PATH")" && pwd)
WS=$(cd "$SCRIPT_DIR/.." && pwd)

CONFIG_FILE="$SCRIPT_DIR/debug_record.yaml"

# Defaults; scripts/debug_record.yaml overrides them.
CFG_DEBUG_PURPOSE=""
CFG_DATA_ROOT="$HOME/slam_debug_data"
CFG_MIN_FREE_GB=10
CFG_CSV_MAX_MB=200
CFG_NAMESPACE=robot_1
CFG_PTP_INTERFACE=enP8p1s0
CFG_PTP_SERVICE=ptp4l-master.service
CFG_ETHTOOL_REFERENCE=docs/time_sync_env.txt
CFG_LIO_CONFIG=""
CFG_FUSION_CONFIG=""
CFG_PARAMS_FILE=""
CFG_MID360_CONFIG=""
CFG_SPORTMODESTATE_TOPIC=/lf/sportmodestate
CFG_USE_MID360=true
CFG_RVIZ=false
CFG_RVIZ_CONFIG=""
CFG_WITH_DRIVER=false
CFG_WITH_FOXGLOVE=false
CFG_FOXGLOVE_PORT=8765
CFG_START_PTP=false
CFG_USE_NX_ENV=false
CFG_READINESS_TIMEOUT_S=20
CFG_STOP_TIMEOUT_S=30
CFG_WATCHDOG_INTERVAL_S=10
CFG_FAST_LIO_REPO=src/external_pkg/slam/LIO/FAST_LIO
CFG_BAG_TOPICS="{ns}/livox/lidar {ns}/livox/imu {ns}/Odometry {ns}/cloud_registered {ns}/path /tf /tf_static {sport_topic} {ns}/lio_degeneracy {ns}/lio_debug_info"
CFG_REQUIRED_TOPICS="{ns}/Odometry {ns}/lio_degeneracy"

# CLI state.
COMMAND=""
FORCE=0
SKIP_CHECKS=""
DURATION=""
PURPOSE=""
DATA_ROOT_OVERRIDE=""
NS_OVERRIDE=""
RVIZ_OVERRIDE=""
RVIZ_CONFIG_OVERRIDE=""
WITH_DRIVER_OVERRIDE=""
WITH_FOXGLOVE_OVERRIDE=""
FOXGLOVE_PORT_OVERRIDE=""
START_PTP_OVERRIDE=""
NX_ENV_OVERRIDE=""
ALL_OVERRIDE=0
MIN_FREE_OVERRIDE=""
CONFIG_OVERRIDE=""

START_EPOCH=""
SESSION_TS=""
SESSION_DIR=""
DATA_ROOT=""
NAMESPACE=""
RUN_DIR=""
STATE_FILE=""
LAUNCH_PID=""
RECORDER_PID=""
BAG_PID=""
BAG_PATH=""
VIEW_PID=""
VIEW_CMD=""
DRIVER_PID=""
DRIVER_CMD=""
FOXGLOVE_PID=""
FOXGLOVE_CMD=""
LAUNCH_CMD=""
RECORDER_CMD=""
BAG_CMD=""
STOP_REQUESTED=0
STOP_REASON=""
FAILED_NODE=""
SKIP_LIST=""

# -----------------------------------------------------------------------------
# basic helpers
# -----------------------------------------------------------------------------
log() {
    printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"
}

warn() {
    printf '[%s][WARN] %s\n' "$(date +%H:%M:%S)" "$*" >&2
}

fail() {
    printf '[%s][ERROR] %s\n' "$(date +%H:%M:%S)" "$*" >&2
    exit 1
}

usage() {
    cat <<'EOF'
Task 8 SLAM data-debug recorder

Usage:
  debug_record.sh start [options]
      --purpose TEXT         Written to README.txt (default: unspecified)
      --namespace NS         ROS namespace of the SLAM chain (default: robot_1)
      --duration SECONDS     Stop automatically after SECONDS (debug runs)
      --data-root PATH       Session root (default: ~/slam_debug_data)
      --config FILE          YAML config (default: scripts/debug_record.yaml)
      --force                Continue after an abnormal previous exit
      --skip-checks LIST     Bench only: comma list of ptp,ethtool,disk,yaml,
                             sportmodestate,nodes,packages,or 'all'
      --rviz / --no-rviz     Also open the RViz real-time pose view
                             (separate process; default: false)
      --rviz-config FILE     RViz config (default: package pose_debug.rviz)
      --with-driver          Also start go2w_driver (needed to move the robot)
      --with-foxglove        Also start foxglove_bridge for remote 3D viewing
      --foxglove-port N      Foxglove WebSocket port (default: 8765)
      --start-ptp            Try `sudo -n systemctl start` for the PTP service
      --nx-env               Source deploy/nx/env.sh (CycloneDDS/unitree_go/NX install)
      --all                  with-driver + with-foxglove + start-ptp + rviz
                             (+ nx-env when deploy/nx/config.env exists)
      --min-free-gb N        Override the minimum free disk space

  debug_record.sh stop [--data-root PATH] [--config FILE]
      Gracefully stop the running session (bag first, then CSV, then SLAM).

  debug_record.sh view [--data-root PATH] [--config FILE] [--rviz-config FILE]
      Open the RViz pose view against the running SLAM session.

  debug_record.sh status [--data-root PATH] [--config FILE]
      Print the running session, its processes, its size and the view process.

Stop only with `stop` or Ctrl+C. Never kill -9: the bag tail may be lost.
EOF
}

expand_path() {
    local value=$1
    value=${value/#\~/$HOME}
    value=${value//"{ws}"/$WS}
    if [[ $value != /* ]]; then
        value="$WS/$value"
    fi
    printf '%s' "$value"
}

cfg_bool() {
    [[ $1 == true || $1 == True || $1 == 1 || $1 == yes ]]
}

# -----------------------------------------------------------------------------
# configuration
# -----------------------------------------------------------------------------
load_config() {
    [[ -f $CONFIG_FILE ]] || fail "配置文件不存在: $CONFIG_FILE"
    local assignments
    assignments=$(/usr/bin/python3 - "$CONFIG_FILE" <<'PY'
import shlex
import sys

import yaml

path = sys.argv[1]
with open(path, encoding='utf-8') as stream:
    data = yaml.safe_load(stream) or {}
if not isinstance(data, dict):
    raise SystemExit('%s: root must be a mapping' % path)

known = {
    'debug_purpose': 'CFG_DEBUG_PURPOSE',
    'data_root': 'CFG_DATA_ROOT',
    'min_free_gb': 'CFG_MIN_FREE_GB',
    'csv_max_mb': 'CFG_CSV_MAX_MB',
    'namespace': 'CFG_NAMESPACE',
    'ptp_interface': 'CFG_PTP_INTERFACE',
    'ptp_service': 'CFG_PTP_SERVICE',
    'ethtool_reference': 'CFG_ETHTOOL_REFERENCE',
    'lio_config': 'CFG_LIO_CONFIG',
    'fusion_config': 'CFG_FUSION_CONFIG',
    'params_file': 'CFG_PARAMS_FILE',
    'mid360_config': 'CFG_MID360_CONFIG',
    'sportmodestate_topic': 'CFG_SPORTMODESTATE_TOPIC',
    'use_mid360': 'CFG_USE_MID360',
    'rviz': 'CFG_RVIZ',
    'rviz_config': 'CFG_RVIZ_CONFIG',
    'with_driver': 'CFG_WITH_DRIVER',
    'with_foxglove': 'CFG_WITH_FOXGLOVE',
    'foxglove_port': 'CFG_FOXGLOVE_PORT',
    'start_ptp': 'CFG_START_PTP',
    'use_nx_env': 'CFG_USE_NX_ENV',
    'readiness_timeout_s': 'CFG_READINESS_TIMEOUT_S',
    'stop_timeout_s': 'CFG_STOP_TIMEOUT_S',
    'watchdog_interval_s': 'CFG_WATCHDOG_INTERVAL_S',
    'fast_lio_repo': 'CFG_FAST_LIO_REPO',
    'bag_topics': 'CFG_BAG_TOPICS',
    'required_topics': 'CFG_REQUIRED_TOPICS',
}
unknown = sorted(set(data) - set(known))
if unknown:
    raise SystemExit('%s: unknown keys: %s' % (path, ', '.join(unknown)))

for key, name in known.items():
    if key not in data:
        continue
    value = data[key]
    if isinstance(value, bool):
        value = 'true' if value else 'false'
    elif isinstance(value, (list, tuple)):
        if any(',' in str(item) or ' ' in str(item) for item in value):
            raise SystemExit('%s: list items must not contain spaces/commas: %r'
                             % (path, value))
        value = ' '.join(str(item) for item in value)
    print('%s=%s' % (name, shlex.quote(str(value))))
PY
) || fail "配置文件解析失败: $CONFIG_FILE"
    eval "$assignments"

    DATA_ROOT=$(expand_path "${DATA_ROOT_OVERRIDE:-$CFG_DATA_ROOT}")
    RUN_DIR="$DATA_ROOT/.run"
    STATE_FILE="$RUN_DIR/session.env"
    NAMESPACE=${NS_OVERRIDE:-$CFG_NAMESPACE}
    NAMESPACE=${NAMESPACE#/}
    NAMESPACE=${NAMESPACE%/}
    PURPOSE=${PURPOSE:-${CFG_DEBUG_PURPOSE:-unspecified}}
    if [[ -n $RVIZ_OVERRIDE ]]; then
        CFG_RVIZ=$RVIZ_OVERRIDE
    fi
    if [[ -n $RVIZ_CONFIG_OVERRIDE ]]; then
        CFG_RVIZ_CONFIG=$(expand_path "$RVIZ_CONFIG_OVERRIDE")
    fi
    if [[ -n $MIN_FREE_OVERRIDE ]]; then
        CFG_MIN_FREE_GB=$MIN_FREE_OVERRIDE
    fi
    if [[ -n $WITH_DRIVER_OVERRIDE ]]; then
        CFG_WITH_DRIVER=$WITH_DRIVER_OVERRIDE
    fi
    if [[ -n $WITH_FOXGLOVE_OVERRIDE ]]; then
        CFG_WITH_FOXGLOVE=$WITH_FOXGLOVE_OVERRIDE
    fi
    if [[ -n $FOXGLOVE_PORT_OVERRIDE ]]; then
        CFG_FOXGLOVE_PORT=$FOXGLOVE_PORT_OVERRIDE
    fi
    if [[ -n $START_PTP_OVERRIDE ]]; then
        CFG_START_PTP=$START_PTP_OVERRIDE
    fi
    if [[ -n $NX_ENV_OVERRIDE ]]; then
        CFG_USE_NX_ENV=$NX_ENV_OVERRIDE
    fi
    if (( ALL_OVERRIDE )); then
        cfg_bool "$CFG_WITH_DRIVER" || CFG_WITH_DRIVER=true
        cfg_bool "$CFG_WITH_FOXGLOVE" || CFG_WITH_FOXGLOVE=true
        cfg_bool "$CFG_START_PTP" || CFG_START_PTP=true
        [[ -n $RVIZ_OVERRIDE ]] || CFG_RVIZ=true
        if [[ -f "$WS/deploy/nx/config.env" ]]; then
            CFG_USE_NX_ENV=true
        fi
    fi
    SKIP_LIST=$(printf '%s' "$SKIP_CHECKS" | tr -d ' ')
    SKIP_LIST=${SKIP_LIST#,}
    SKIP_LIST=${SKIP_LIST%,}
}

check_enabled() {
    [[ $SKIP_LIST == all ]] && return 1
    [[ ",$SKIP_LIST," != *",$1,"* ]]
}

# -----------------------------------------------------------------------------
# environment
# -----------------------------------------------------------------------------
setup_ros() {
    if cfg_bool "$CFG_USE_NX_ENV"; then
        [[ -f "$WS/deploy/nx/env.sh" ]] || \
            fail "use_nx_env=true 但缺少 $WS/deploy/nx/env.sh"
        set +u
        # shellcheck disable=SC1090
        source "$WS/deploy/nx/env.sh" || {
            set -u
            fail "deploy/nx/env.sh 加载失败（检查 deploy/nx/config.env、GO2W_NET_IFACE 和硬件 overlay）"
        }
        if [[ -f "$WS/install/local_setup.bash" ]]; then
            # shellcheck disable=SC1090
            source "$WS/install/local_setup.bash"
        fi
        set -u
        if [[ -n ${ROBOT_NAMESPACE:-} && ${ROBOT_NAMESPACE#/} != "${NAMESPACE:-}" ]]; then
            warn "NX config 的 ROBOT_NAMESPACE=${ROBOT_NAMESPACE} 与 --namespace=${NAMESPACE:-} 不一致；话题可能对不上"
        fi
        mkdir -p "$RUN_DIR/ros_home" "$RUN_DIR/ros_log" 2>/dev/null || true
        export ROS_HOME="${ROS_HOME:-$RUN_DIR/ros_home}"
        export ROS_LOG_DIR="${ROS_LOG_DIR:-$RUN_DIR/ros_log}"
        return 0
    fi
    set +u
    if [[ -n ${ROS_SETUP:-} ]]; then
        # shellcheck disable=SC1090
        source "$ROS_SETUP"
    elif [[ -n ${ROS_DISTRO:-} && -f /opt/ros/${ROS_DISTRO}/setup.bash ]]; then
        # shellcheck disable=SC1090
        source "/opt/ros/${ROS_DISTRO}/setup.bash"
    elif [[ -f /opt/ros/humble/setup.bash ]]; then
        # shellcheck disable=SC1090
        source /opt/ros/humble/setup.bash
    else
        set -u
        fail "找不到 ROS 环境（/opt/ros/humble/setup.bash）；请设置 ROS_SETUP 或 ROS_DISTRO"
    fi
    if [[ -f "$WS/install/local_setup.bash" ]]; then
        # shellcheck disable=SC1090
        source "$WS/install/local_setup.bash"
    else
        set -u
        fail "工作空间尚未构建: $WS/install/local_setup.bash 不存在（先运行 bash build.sh）"
    fi
    set -u
    mkdir -p "$RUN_DIR/ros_home" "$RUN_DIR/ros_log" 2>/dev/null || true
    export ROS_HOME="${ROS_HOME:-$RUN_DIR/ros_home}"
    export ROS_LOG_DIR="${ROS_LOG_DIR:-$RUN_DIR/ros_log}"
}

resolve_view_config() {
    if [[ -n $CFG_RVIZ_CONFIG ]]; then
        CFG_RVIZ_CONFIG=$(expand_path "$CFG_RVIZ_CONFIG")
    else
        local installed="$WS/install/slam_debug_recorder/share/slam_debug_recorder/rviz/pose_debug.rviz"
        local source="$WS/src/slam/slam_debug_recorder/rviz/pose_debug.rviz"
        if [[ -f $installed ]]; then
            CFG_RVIZ_CONFIG=$installed
        elif [[ -f $source ]]; then
            CFG_RVIZ_CONFIG=$source
        else
            CFG_RVIZ_CONFIG=""
        fi
    fi
}

resolve_paths() {
    if [[ -z $CFG_LIO_CONFIG ]]; then
        local installed="$WS/install/fast_lio/share/fast_lio/config/mid360.yaml"
        local source="$WS/src/external_pkg/slam/LIO/FAST_LIO/config/mid360.yaml"
        if [[ -f $installed ]]; then
            CFG_LIO_CONFIG=$installed
        elif [[ -f $source ]]; then
            CFG_LIO_CONFIG=$source
        else
            fail "找不到 FAST-LIO 配置文件（install/fast_lio 或 src/.../config/mid360.yaml）"
        fi
    fi
    CFG_LIO_CONFIG=$(expand_path "$CFG_LIO_CONFIG")
    [[ -f $CFG_LIO_CONFIG ]] || fail "lio_config 不存在: $CFG_LIO_CONFIG"

    if [[ -n $CFG_FUSION_CONFIG ]]; then
        CFG_FUSION_CONFIG=$(expand_path "$CFG_FUSION_CONFIG")
    else
        local installed_fusion="$WS/install/fast_lio/share/fast_lio/config/fusion.yaml"
        local source_fusion="$WS/src/external_pkg/slam/LIO/FAST_LIO/config/fusion.yaml"
        if [[ -f $installed_fusion ]]; then
            CFG_FUSION_CONFIG=$installed_fusion
        elif [[ -f $source_fusion ]]; then
            CFG_FUSION_CONFIG=$source_fusion
        else
            fail "找不到 FAST-LIO fusion 配置文件（fusion.yaml）"
        fi
    fi
    [[ -f $CFG_FUSION_CONFIG ]] || fail "fusion_config 不存在: $CFG_FUSION_CONFIG"

    if [[ -n $CFG_PARAMS_FILE ]]; then
        CFG_PARAMS_FILE=$(expand_path "$CFG_PARAMS_FILE")
        [[ -f $CFG_PARAMS_FILE ]] || fail "params_file 不存在: $CFG_PARAMS_FILE"
    fi
    if [[ -n $CFG_MID360_CONFIG ]]; then
        CFG_MID360_CONFIG=$(expand_path "$CFG_MID360_CONFIG")
    else
        CFG_MID360_CONFIG="$WS/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json"
        if [[ ! -f $CFG_MID360_CONFIG ]]; then
            CFG_MID360_CONFIG="$WS/src/driver/livox_ros_driver2/config/MID360_config.json"
        fi
    fi
    CFG_ETHTOOL_REFERENCE=$(expand_path "$CFG_ETHTOOL_REFERENCE")
    resolve_view_config
    if cfg_bool "$CFG_USE_MID360" && [[ ! -f $CFG_MID360_CONFIG ]]; then
        fail "找不到 Mid-360 驱动配置 MID360_config.json: $CFG_MID360_CONFIG"
    fi
}

# -----------------------------------------------------------------------------
# preflight checks
# -----------------------------------------------------------------------------
check_packages() {
    local pkg
    for pkg in fast_lio slam_debug_recorder; do
        if ! ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
            fail "ROS 包不可用: $pkg。请先构建（bash build.sh --packages-select $pkg 或完整构建）"
        fi
    done
    if cfg_bool "$CFG_USE_MID360"; then
        ros2 pkg prefix livox_ros_driver2 >/dev/null 2>&1 ||
            fail "ROS 包不可用: livox_ros_driver2。无法启动 Mid-360 驱动。"
    fi
    if cfg_bool "$CFG_WITH_DRIVER"; then
        ros2 pkg prefix go2w_driver >/dev/null 2>&1 ||
            fail "with_driver=true 但 go2w_driver 不可用。请先在 NX 上构建 go2w_driver（deploy/nx/install.sh）并 source 对应环境。"
    fi
    if cfg_bool "$CFG_WITH_FOXGLOVE"; then
        ros2 pkg prefix foxglove_bridge >/dev/null 2>&1 ||
            fail "with_foxglove=true 但 foxglove_bridge 不可用。请安装 ros-humble-foxglove-bridge。"
    fi
}

check_ptp() {
    local iface=$CFG_PTP_INTERFACE
    local pid cmdline found=0
    while read -r pid; do
        [[ -z $pid ]] && continue
        cmdline=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null) || continue
        if [[ " $cmdline " == *" -i $iface "* ]]; then
            found=1
            if [[ " $cmdline " == *" -S "* ]]; then
                log "PTP Master 正常: pid=$pid ${cmdline% }"
                return 0
            fi
            fail "ptp4l 正在运行但未使用 -S（检测到: ${cmdline% }）。\
$iface 无 PTP 硬件时钟，禁止使用 -H。请重启：sudo ptp4l -i $iface -S -m -l 6"
        fi
    done < <(pgrep -x ptp4l || true)

    if (( found == 0 )); then
        fail "PTP Master 未运行：未找到 'ptp4l -i $iface -S'。\
请先启动 PTP（sudo bash scripts/ptp4l_master.sh 或 sudo systemctl start $CFG_PTP_SERVICE），\
否则时间戳不可用，拒绝记录无效数据。"
    fi
}

check_ethtool() {
    local iface=$CFG_PTP_INTERFACE
    command -v ethtool >/dev/null 2>&1 ||
        fail "ethtool 不可用；无法确认 $iface 的 PTP 能力（Task 0.2 环境证据）。"

    local current reference
    current=$(ethtool -T "$iface" 2>&1) ||
        fail "ethtool -T $iface 失败: $current"

    [[ -f $CFG_ETHTOOL_REFERENCE ]] ||
        fail "缺少 ethtool 参考文件: $CFG_ETHTOOL_REFERENCE（应在 Orin 上由 Task 0.2 生成）"
    reference=$(cat "$CFG_ETHTOOL_REFERENCE")
    if grep -q '<fill on Orin>' "$CFG_ETHTOOL_REFERENCE"; then
        fail "$CFG_ETHTOOL_REFERENCE 仍是模板，尚未在 Orin 上采集真实输出。\
请先执行: ethtool -T $iface | tee $CFG_ETHTOOL_REFERENCE"
    fi
    grep -q 'PTP Hardware Clock: none' <<<"$reference" ||
        fail "$CFG_ETHTOOL_REFERENCE 未记录 'PTP Hardware Clock: none'；\
参考文件与当前硬件不符，禁止继续（先用 -S 核对 $iface）。"

    signature() {
        grep -E 'PTP Hardware Clock|software-(transmit|receive|system-clock)|Hardware (Transmit|Receive) Timestamp' <<<"$1" |
            sed 's/[[:space:]]\{1,\}/ /g; s/^ //; s/ $//' | sort
    }
    local current_sig reference_sig
    current_sig=$(signature "$current")
    reference_sig=$(signature "$reference")
    [[ -n $current_sig ]] || fail "ethtool -T $iface 输出无法识别: $current"
    if [[ "$current_sig" != "$reference_sig" ]]; then
        fail "ethtool -T $iface 输出与 $CFG_ETHTOOL_REFERENCE 不一致；\
可能是换机器/换网口。当前:
$current_sig
参考:
$reference_sig"
    fi
    grep -q 'PTP Hardware Clock: none' <<<"$current" ||
        fail "检测到 PTP 硬件时钟，与项目固定使用软件时间戳 -S 的前提不符：$current"
    log "ethtool -T $iface 与参考一致（PTP Hardware Clock: none）"
}

check_disk() {
    mkdir -p "$DATA_ROOT" || fail "无法创建数据目录: $DATA_ROOT"
    local avail_kb avail_gb
    avail_kb=$(df -Pk "$DATA_ROOT" | awk 'NR==2 {print $4}')
    [[ -n $avail_kb ]] || fail "无法读取 $DATA_ROOT 的磁盘剩余空间"
    avail_gb=$(( avail_kb / 1024 / 1024 ))
    if (( avail_gb < CFG_MIN_FREE_GB )); then
        fail "磁盘剩余空间不足：$DATA_ROOT 仅 ${avail_gb} GB，要求至少 ${CFG_MIN_FREE_GB} GB。\
请清理后重试（rosbag 会迅速占满磁盘）。"
    fi
    log "磁盘可用 ${avail_gb} GB（阈值 ${CFG_MIN_FREE_GB} GB）"
}

check_lio_yaml() {
    local result
    result=$(/usr/bin/python3 - "$CFG_LIO_CONFIG" <<'PY'
import sys

import yaml

path = sys.argv[1]
with open(path, encoding='utf-8') as stream:
    data = yaml.safe_load(stream) or {}
root = data.get('/**', data.get('/**:', {}))
params = root.get('ros__parameters', {}) if isinstance(root, dict) else {}
mapping = params.get('mapping', {}) if isinstance(params, dict) else {}
value = mapping.get('lidar_update_enabled') if isinstance(mapping, dict) else None
if value is not True:
    print('%s: mapping.lidar_update_enabled=%r，必须为 true（否则 /Odometry 只是惯性递推，'
          '退化/融合调试数据无效）' % (path, value))
    sys.exit(1)
print('mapping.lidar_update_enabled=true')
PY
) || fail "$result"
    log "FAST-LIO 参数检查通过: $result"
}

check_sport_topic() {
    local topic=$CFG_SPORTMODESTATE_TOPIC
    local timeout=${CFG_READINESS_TIMEOUT_S:-20}
    local deadline=$((SECONDS + timeout))
    log "等待 SportModeState 话题 $topic（最多 ${timeout}s）"
    while (( SECONDS < deadline )); do
        if timeout 10 ros2 topic list --no-daemon --spin-time 1 2>/dev/null |
                grep -qxF "$topic"; then
            log "SportModeState 话题存在: $topic"
            return 0
        fi
        sleep 1
    done
    fail "未发现 SportModeState 话题 $topic。融合速度观测缺失，拒绝记录。\
请先启动 Go2 状态源（固件 DDS / go2w_driver），或用 --skip-checks sportmodestate 做台架调试。"
}

check_no_conflict_nodes() {
    local nodes
    nodes=$(timeout 10 ros2 node list --no-daemon --spin-time 1 2>/dev/null || true)
    local name
    for name in "/${NAMESPACE}/fast_lio" "/${NAMESPACE}/livox_lidar_publisher" "/slam_debug_recorder"; do
        [[ -z $NAMESPACE && $name == //* ]] && name=${name#/}
        if grep -qxF "$name" <<<"$nodes"; then
            fail "检测到节点已在运行: $name。\
请先停止现有 SLAM/记录（./debug_record.sh stop 或对应 launch），避免重复订阅/写入。"
        fi
    done
    if cfg_bool "$CFG_WITH_DRIVER"; then
        name="/${NAMESPACE}/go2w_driver"
        [[ -z $NAMESPACE ]] && name=/go2w_driver
        grep -qxF "$name" <<<"$nodes" &&
            fail "with_driver=true 但检测到 $name 已在运行；先停止已有驱动。"
    fi
    if cfg_bool "$CFG_WITH_FOXGLOVE"; then
        grep -qxF "/foxglove_bridge" <<<"$nodes" &&
            fail "with_foxglove=true 但 /foxglove_bridge 已在运行。"
    fi
}

maybe_start_ptp() {
    cfg_bool "$CFG_START_PTP" || return 0
    if pgrep -x ptp4l >/dev/null 2>&1; then
        return 0
    fi
    log "尝试启动 PTP 服务: $CFG_PTP_SERVICE"
    if sudo -n systemctl start "$CFG_PTP_SERVICE" 2>/dev/null; then
        sleep 1
        return 0
    fi
    warn "无法自动启动 PTP（需要免密 sudo 或手动启动 $CFG_PTP_SERVICE）；继续前置检查"
    return 1
}

run_check() {
    local name=$1 function=$2
    if check_enabled "$name"; then
        "$function"
    else
        warn "跳过前置检查: $name（--skip-checks）"
    fi
}

# -----------------------------------------------------------------------------
# session preparation
# -----------------------------------------------------------------------------
ensure_no_session() {
    mkdir -p "$RUN_DIR" || fail "无法创建运行目录: $RUN_DIR"
    if [[ -f $STATE_FILE ]]; then
        local keep_namespace=$NAMESPACE keep_purpose=$PURPOSE
        # shellcheck disable=SC1090
        set +u
        source "$STATE_FILE"
        set -u
        local stale_purpose=${PURPOSE:-unspecified}
        local stale_namespace=${NAMESPACE:-}
        NAMESPACE=$keep_namespace
        PURPOSE=$keep_purpose
        local old_script=${SCRIPT_PID:-0}
        local old_session=${SESSION_DIR:-unknown}
        if [[ $old_script =~ ^[0-9]+$ ]] && kill -0 "$old_script" 2>/dev/null; then
            fail "已有记录会话正在运行：$old_session (pid $old_script)。\
请先执行 ./debug_record.sh stop。"
        fi
        if (( ! FORCE )); then
            fail "检测到上次异常退出（会话: $old_session）。\
确认没有残留进程后可加 --force 继续；下次请用 stop 或 Ctrl+C 正常结束。"
        fi
        warn "检测到上次异常退出（$old_session），--force 收尾旧会话后继续"
        setup_ros
        stop_driver
        stop_bag
        stop_recorder
        stop_foxglove
        stop_view
        stop_launch
        if [[ -n ${SESSION_DIR:-} && -d ${SESSION_DIR:-} ]]; then
            STOP_REASON="上次异常退出（start --force 收尾）"
            FAILED_NODE=""
            write_ptp_log
            write_rosbag_info || true
            local PURPOSE=$stale_purpose NAMESPACE=$stale_namespace
            write_readme
            {
                echo "stopped_at: $(date -Is)"
                echo "reason: $STOP_REASON"
                echo "failed_node: none"
                echo "duration_s: $(( $(date +%s) - ${START_EPOCH:-$(date +%s)} ))"
            } > "$SESSION_DIR/meta/stop_reason.txt"
        fi
        rm -f "$STATE_FILE"
        LAUNCH_PID=""
        RECORDER_PID=""
        BAG_PID=""
    fi
    local lock
    lock=$(find "$DATA_ROOT" -maxdepth 4 -name '*.lock' -print -quit 2>/dev/null || true)
    if [[ -n $lock ]]; then
        if (( ! FORCE )); then
            fail "发现未清理的锁文件: $lock。上次可能异常退出；确认后可加 --force 继续。"
        fi
        warn "发现锁文件: $lock（--force 继续）"
    fi
}

create_session() {
    START_EPOCH=$(date +%s)
    SESSION_TS=$(date +%Y%m%d_%H%M%S)
    SESSION_DIR="$DATA_ROOT/$SESSION_TS"
    local suffix=1
    while [[ -e $SESSION_DIR ]]; do
        SESSION_DIR="$DATA_ROOT/${SESSION_TS}_$suffix"
        suffix=$((suffix + 1))
    done
    mkdir -p "$SESSION_DIR"/{bag,csv,log,meta} ||
        fail "无法创建会话目录: $SESSION_DIR"
    export ROS_HOME="$SESSION_DIR/log/ros_home"
    export ROS_LOG_DIR="$SESSION_DIR/log/ros_log"
    mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"

    BAG_PATH="$SESSION_DIR/bag/slam_$SESSION_TS"
    log "会话目录: $SESSION_DIR"
}

save_state() {
    {
        printf 'SESSION_DIR=%q\n' "$SESSION_DIR"
        printf 'SESSION_TS=%q\n' "$SESSION_TS"
        printf 'START_EPOCH=%q\n' "$START_EPOCH"
        printf 'SCRIPT_PID=%q\n' "$$"
        printf 'LAUNCH_PID=%q\n' "$LAUNCH_PID"
        printf 'RECORDER_PID=%q\n' "$RECORDER_PID"
        printf 'BAG_PID=%q\n' "$BAG_PID"
        printf 'BAG_PATH=%q\n' "$BAG_PATH"
        printf 'VIEW_PID=%q\n' "$VIEW_PID"
        printf 'DRIVER_PID=%q\n' "$DRIVER_PID"
        printf 'FOXGLOVE_PID=%q\n' "$FOXGLOVE_PID"
        printf 'CFG_RVIZ_CONFIG=%q\n' "$CFG_RVIZ_CONFIG"
        printf 'CFG_USE_NX_ENV=%q\n' "$CFG_USE_NX_ENV"
        printf 'PURPOSE=%q\n' "$PURPOSE"
        printf 'NAMESPACE=%q\n' "$NAMESPACE"
        printf 'DATA_ROOT=%q\n' "$DATA_ROOT"
        printf 'WS=%q\n' "$WS"
    } > "$STATE_FILE"
}

load_state() {
    [[ -f $STATE_FILE ]] || return 1
    # shellcheck disable=SC1090
    set +u
    source "$STATE_FILE"
    set -u
    RUN_DIR="$DATA_ROOT/.run"
    return 0
}

# -----------------------------------------------------------------------------
# metadata
# -----------------------------------------------------------------------------
write_config_snapshot() {
    /usr/bin/python3 - "$SESSION_DIR/meta/config_snapshot.yaml" \
        "$CFG_LIO_CONFIG" "$CONFIG_FILE" "$CFG_PARAMS_FILE" "$CFG_FUSION_CONFIG" <<'PY'
import sys

import yaml

out, lio, debug, params, fusion = sys.argv[1:6]


def load(path):
    if not path:
        return None
    with open(path, encoding='utf-8') as stream:
        return yaml.safe_load(stream)


snapshot = {
    'captured_at': __import__('datetime').datetime.now().astimezone().isoformat(),
    'lio_config': {'path': lio, 'content': load(lio)},
    'fusion_config': {'path': fusion, 'content': load(fusion)},
    'debug_record_config': {'path': debug, 'content': load(debug)},
}
if params:
    snapshot['nav_params_file'] = {'path': params, 'content': load(params)}
with open(out, 'w', encoding='utf-8') as stream:
    yaml.safe_dump(snapshot, stream, sort_keys=False, allow_unicode=True)
PY
}

write_git_commit() {
    local repo="${CFG_FAST_LIO_REPO}"
    [[ $repo = /* ]] || repo="$WS/$repo"
    {
        echo "captured_at: $(date -Is)"
        echo "workspace: $WS"
        if git -C "$WS" rev-parse --git-dir >/dev/null 2>&1; then
            echo "workspace_commit: $(git -C "$WS" rev-parse HEAD 2>/dev/null)"
            echo "workspace_branch: $(git -C "$WS" rev-parse --abbrev-ref HEAD 2>/dev/null)"
            echo "workspace_dirty_files: $(git -C "$WS" status --porcelain 2>/dev/null | wc -l)"
        else
            echo "workspace_commit: not-a-git-repo"
        fi
        if git -C "$repo" rev-parse --git-dir >/dev/null 2>&1; then
            echo "fast_lio_repo: $repo"
            echo "fast_lio_commit: $(git -C "$repo" rev-parse HEAD 2>/dev/null)"
            echo "fast_lio_branch: $(git -C "$repo" rev-parse --abbrev-ref HEAD 2>/dev/null)"
            echo "fast_lio_dirty_files: $(git -C "$repo" status --porcelain 2>/dev/null | wc -l)"
        else
            echo "fast_lio_repo: $repo (not a git repo)"
        fi
    } > "$SESSION_DIR/meta/git_commit.txt"
}

write_env() {
    {
        echo "# Task 8 debug session environment"
        echo "captured_at: $(date -Is)"
        echo "hostname: $(hostname)"
        echo "kernel: $(uname -a)"
        echo "ros_distro: ${ROS_DISTRO:-unknown}"
        echo "rmw: ${RMW_IMPLEMENTATION:-default}"
        echo "ros_domain_id: ${ROS_DOMAIN_ID:-0}"
        echo "namespace: $NAMESPACE"
        echo "ptp_interface: $CFG_PTP_INTERFACE"
        echo "ptp_mode: software timestamp (-S), expected accuracy ~0.3-2 ms"
        echo "ptp_process: $(pgrep -ax ptp4l | head -n 1)"
        echo "lio_config: $CFG_LIO_CONFIG"
        echo "fusion_config: $CFG_FUSION_CONFIG"
        echo "params_file: $CFG_PARAMS_FILE"
        echo "with_driver: $CFG_WITH_DRIVER"
        echo "with_foxglove: $CFG_WITH_FOXGLOVE"
        echo "use_nx_env: $CFG_USE_NX_ENV"
        echo "workspace: $WS"
    } > "$SESSION_DIR/meta/env.txt"
}

write_ethtool_snapshot() {
    if command -v ethtool >/dev/null 2>&1; then
        ethtool -T "$CFG_PTP_INTERFACE" > "$SESSION_DIR/meta/ethtool_T.txt" 2>&1 || true
    else
        echo "ethtool not available on this host" > "$SESSION_DIR/meta/ethtool_T.txt"
    fi
}

build_commands() {
    local lio_args=(
        "robot_namespace:=$NAMESPACE"
        "use_sim_time:=false"
        "lio_config:=$CFG_LIO_CONFIG"
        "fusion_config:=$CFG_FUSION_CONFIG"
        "start_recorder:=false"
        "use_mid360:=$CFG_USE_MID360"
        "use_rviz:=false"
        "publish_static_lidar_tf:=true"
    )
    if [[ -n $CFG_PARAMS_FILE ]]; then
        lio_args+=("params_file:=$CFG_PARAMS_FILE")
    fi
    if cfg_bool "$CFG_USE_MID360" && [[ -n $CFG_MID360_CONFIG ]]; then
        lio_args+=("mid360_config:=$CFG_MID360_CONFIG")
    fi
    LAUNCH_CMD="ros2 launch slam_debug_recorder slam_debug.launch.py ${lio_args[*]}"
    RECORDER_CMD="ros2 run slam_debug_recorder slam_debug_recorder --ros-args"
    RECORDER_CMD+=" -p output_dir:=$SESSION_DIR/csv"
    RECORDER_CMD+=" -p namespace:=$NAMESPACE"
    RECORDER_CMD+=" -p sport_topic:=$CFG_SPORTMODESTATE_TOPIC"
    RECORDER_CMD+=" -p csv_max_mb:=$CFG_CSV_MAX_MB"
    local bag_topics=()
    local topic
    for topic in $CFG_BAG_TOPICS; do
        topic=${topic//\{ns\}/$NAMESPACE}
        topic=${topic//\{sport_topic\}/$CFG_SPORTMODESTATE_TOPIC}
        topic=${topic//\/\//\/}
        bag_topics+=("$topic")
    done
    BAG_CMD="ros2 bag record -o $BAG_PATH ${bag_topics[*]}"
    local fixed="${NAMESPACE:+$NAMESPACE/}odom"
    VIEW_CMD="rviz2 -d $CFG_RVIZ_CONFIG -f $fixed"
    if [[ -n $NAMESPACE ]]; then
        VIEW_CMD+=" --ros-args -r __ns:=/$NAMESPACE"
    fi
    DRIVER_CMD=""
    if cfg_bool "$CFG_WITH_DRIVER"; then
        DRIVER_CMD="ros2 launch go2w_driver go2w_driver.launch.py robot_namespace:=$NAMESPACE"
    fi
    FOXGLOVE_CMD=""
    if cfg_bool "$CFG_WITH_FOXGLOVE"; then
        FOXGLOVE_CMD="ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=$CFG_FOXGLOVE_PORT -p address:=0.0.0.0"
    fi
}

write_launch_snapshot() {
    {
        echo "# Commands actually executed for this session"
        echo "started_at: $(date -Is)"
        echo
        echo "launch: $LAUNCH_CMD"
        echo "recorder: $RECORDER_CMD"
        echo "bag: $BAG_CMD"
        echo "view: ${VIEW_CMD:-disabled}"
        echo "driver: ${DRIVER_CMD:-disabled}"
        echo "foxglove: ${FOXGLOVE_CMD:-disabled}"
        echo "start_ptp: $CFG_START_PTP"
        echo "use_nx_env: $CFG_USE_NX_ENV"
        echo
        echo "namespace: $NAMESPACE"
        echo "lio_config: $CFG_LIO_CONFIG"
        echo "fusion_config: $CFG_FUSION_CONFIG"
        echo "params_file: $CFG_PARAMS_FILE"
        echo "mid360_config: $CFG_MID360_CONFIG"
        echo "sportmodestate_topic: $CFG_SPORTMODESTATE_TOPIC"
        echo "bag_topics: $CFG_BAG_TOPICS"
        echo "started_checks: ptp, ethtool, disk, lio_yaml, sportmodestate, nodes"
        echo "skipped_checks: ${SKIP_LIST:-none}"
    } > "$SESSION_DIR/meta/launch_snapshot.txt"
}

write_ptp_log() {
    local out="$SESSION_DIR/log/ptp4l.log"
    {
        echo "# ptp4l snapshot captured at $(date -Is)"
        echo "# The master is a system service; the script never stops it."
        echo
        if command -v journalctl >/dev/null 2>&1; then
            journalctl -u "$CFG_PTP_SERVICE" --since "@$START_EPOCH" --no-pager 2>&1 |
                tail -n 2000 || true
        fi
        echo
        echo "--- pgrep ptp4l ---"
        pgrep -ax ptp4l 2>/dev/null || echo "not running"
    } > "$out"
}

write_rosbag_info() {
    local out="$SESSION_DIR/meta/rosbag_info.txt"
    if [[ -n $BAG_PATH && -d $BAG_PATH ]]; then
        setup_ros
        if ! timeout 120 ros2 bag info "$BAG_PATH" > "$out" 2>&1; then
            echo "ros2 bag info failed; see log/bag.log" >> "$out"
            return 1
        fi
        return 0
    fi
    echo "no bag directory was produced" > "$out"
    return 1
}

write_readme() {
    local created
    created=$(date -Is -d "@$START_EPOCH" 2>/dev/null || date -Is)
    local purpose
    purpose=$(printf '%s' "$PURPOSE" | tr '\n' ' ')
    cat > "$SESSION_DIR/README.txt" <<EOF
purpose: ${purpose:-unspecified}
created: $created
host: $(hostname)
namespace: $NAMESPACE
session: $SESSION_DIR

# Replay / analysis (run after sourcing ROS 2 and $WS/install/local_setup.bash):
replay:  ros2 bag play "$BAG_PATH"
analyze: /usr/bin/python3 "$WS/tools/analyze_debug.py" "$SESSION_DIR/csv"
view:    "$SCRIPT_PATH" view --data-root "$DATA_ROOT"

# Notes:
# - Stop recordings with ./debug_record.sh stop or Ctrl+C; never kill -9.
# - The optional RViz pose view runs as a separate process; stopping it does
#   not stop the recording, and a crashed view never aborts the session.
# - gating.csv/zupt.csv need FAST-LIO's publish_debug_info (the debug launch
#   enables it); without that publisher they only contain their header.
# - time_sync.csv timeout rows mean no fresh SportModeState arrived; this is
#   expected on a bench without the Go2 firmware/DDS source.
EOF
}

# -----------------------------------------------------------------------------
# process control
# -----------------------------------------------------------------------------
pid_alive() {
    [[ -n ${1:-} && $1 =~ ^[0-9]+$ ]] && kill -0 "$1" 2>/dev/null
}

wait_exit() {
    local pid=$1 timeout=$2
    local deadline=$((SECONDS + timeout))
    while pid_alive "$pid"; do
        (( SECONDS >= deadline )) && return 1
        sleep 0.2
    done
    return 0
}

signal_pid() {
    local pid=$1 signal=$2
    local pgid
    pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
    if [[ -n $pgid && $pgid == "$pid" ]]; then
        kill -s "$signal" -- "-$pid" 2>/dev/null
    else
        kill -s "$signal" "$pid" 2>/dev/null
    fi
}

stop_bag() {
    [[ -z $BAG_PID ]] && return 0
    pid_alive "$BAG_PID" || return 0
    log "停止 rosbag record (pid $BAG_PID)，等待 bag flush"
    signal_pid "$BAG_PID" INT
    if wait_exit "$BAG_PID" "${CFG_STOP_TIMEOUT_S:-30}"; then
        return 0
    fi
    warn "rosbag 未在 ${CFG_STOP_TIMEOUT_S}s 内退出；再次 SIGINT，禁止 SIGKILL"
    signal_pid "$BAG_PID" INT
    wait_exit "$BAG_PID" 10 || warn "rosbag 仍未退出；bag 尾部可能不完整，请检查 log/bag.log"
}

stop_recorder() {
    [[ -z $RECORDER_PID ]] && return 0
    pid_alive "$RECORDER_PID" || return 0
    log "停止 slam_debug_recorder (pid $RECORDER_PID)，等待 CSV flush"
    signal_pid "$RECORDER_PID" INT
    if wait_exit "$RECORDER_PID" 15; then
        return 0
    fi
    warn "recorder 未在 15s 内退出，发送 SIGTERM"
    signal_pid "$RECORDER_PID" TERM
    wait_exit "$RECORDER_PID" 5 || warn "recorder 仍未退出；CSV 可能缺少最后几行"
}

stop_launch() {
    [[ -z $LAUNCH_PID ]] && return 0
    pid_alive "$LAUNCH_PID" || return 0
    log "停止 SLAM launch (pid $LAUNCH_PID)"
    signal_pid "$LAUNCH_PID" INT
    if wait_exit "$LAUNCH_PID" 10; then
        return 0
    fi
    warn "launch 未在 10s 内退出，发送 SIGTERM"
    signal_pid "$LAUNCH_PID" TERM
    wait_exit "$LAUNCH_PID" 5 || warn "launch 仍未退出；请检查 log/fast_lio.log"
}

start_view() {
    if ! ros2 pkg prefix rviz2 >/dev/null 2>&1; then
        warn "rviz2 不可用；跳过位姿可视化（安装 ros-humble-rviz2）"
        return 1
    fi
    if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
        warn "DISPLAY/WAYLAND_DISPLAY 未设置；RViz 需要图形界面。\
可在有显示的环境运行 ./debug_record.sh view，或改用 Foxglove 远程查看。"
        return 1
    fi
    if [[ -z $CFG_RVIZ_CONFIG || ! -f $CFG_RVIZ_CONFIG ]]; then
        warn "找不到 RViz 配置: ${CFG_RVIZ_CONFIG:-<empty>}"
        return 1
    fi
    if pid_alive "$VIEW_PID"; then
        return 0
    fi
    local fixed="${NAMESPACE:+$NAMESPACE/}odom"
    local args=(rviz2 -d "$CFG_RVIZ_CONFIG" -f "$fixed")
    if [[ -n $NAMESPACE ]]; then
        args+=(--ros-args -r "__ns:=/$NAMESPACE")
    fi
    log "启动 RViz 位姿视图: ${args[*]}"
    setsid "${args[@]}" >> "$SESSION_DIR/log/rviz.log" 2>&1 < /dev/null &
    VIEW_PID=$!
    sleep 2
    if ! pid_alive "$VIEW_PID"; then
        warn "RViz 启动失败，详见 $SESSION_DIR/log/rviz.log"
        VIEW_PID=""
        return 1
    fi
    if grep -qE 'Failed to create an OpenGL context|Unable to create a suitable GLXContext' \
            "$SESSION_DIR/log/rviz.log" 2>/dev/null; then
        warn "RViz 无法创建 OpenGL 上下文（DISPLAY/GPU 不可用）；已停止视图，录制继续"
        stop_view fast
        return 1
    fi
    log "RViz 已启动 (pid $VIEW_PID)"
    return 0
}

stop_view() {
    local fast=${1:-}
    [[ -z $VIEW_PID ]] && return 0
    if ! pid_alive "$VIEW_PID"; then
        VIEW_PID=""
        return 0
    fi
    log "停止 RViz (pid $VIEW_PID)"
    signal_pid "$VIEW_PID" INT
    if [[ $fast == fast ]]; then
        wait_exit "$VIEW_PID" 2 || signal_pid "$VIEW_PID" TERM
        wait_exit "$VIEW_PID" 2 || warn "RViz 未退出（不影响录制）"
    else
        if ! wait_exit "$VIEW_PID" 5; then
            signal_pid "$VIEW_PID" TERM
            wait_exit "$VIEW_PID" 5 || warn "RViz 未退出，请手动关闭"
        fi
    fi
    VIEW_PID=""
}

start_driver() {
    cfg_bool "$CFG_WITH_DRIVER" || return 0
    if pid_alive "$DRIVER_PID"; then
        return 0
    fi
    log "启动 go2w_driver（--with-driver）"
    setsid ros2 launch go2w_driver go2w_driver.launch.py \
        "robot_namespace:=$NAMESPACE" \
        >> "$SESSION_DIR/log/driver.log" 2>&1 < /dev/null &
    DRIVER_PID=$!
    sleep 1
    if pid_alive "$DRIVER_PID"; then
        log "go2w_driver 已启动 (pid $DRIVER_PID)"
        return 0
    fi
    warn "go2w_driver 启动失败，见 log/driver.log；录制继续"
    DRIVER_PID=""
    return 1
}

stop_driver() {
    [[ -z $DRIVER_PID ]] && return 0
    if ! pid_alive "$DRIVER_PID"; then
        DRIVER_PID=""
        return 0
    fi
    log "停止 go2w_driver (pid $DRIVER_PID)"
    signal_pid "$DRIVER_PID" INT
    if ! wait_exit "$DRIVER_PID" 5; then
        signal_pid "$DRIVER_PID" TERM
        wait_exit "$DRIVER_PID" 5 || warn "go2w_driver 未退出，请手动检查"
    fi
    DRIVER_PID=""
}

start_foxglove() {
    cfg_bool "$CFG_WITH_FOXGLOVE" || return 0
    if pid_alive "$FOXGLOVE_PID"; then
        return 0
    fi
    log "启动 foxglove_bridge（端口 $CFG_FOXGLOVE_PORT）"
    setsid ros2 run foxglove_bridge foxglove_bridge --ros-args \
        -p "port:=$CFG_FOXGLOVE_PORT" \
        -p "address:=0.0.0.0" \
        >> "$SESSION_DIR/log/foxglove.log" 2>&1 < /dev/null &
    FOXGLOVE_PID=$!
    sleep 1
    if pid_alive "$FOXGLOVE_PID"; then
        log "Foxglove 已启动: ws://$(hostname -I 2>/dev/null | awk '{print $1}'):$CFG_FOXGLOVE_PORT"
        return 0
    fi
    warn "foxglove_bridge 启动失败，见 log/foxglove.log；录制继续"
    FOXGLOVE_PID=""
    return 1
}

stop_foxglove() {
    [[ -z $FOXGLOVE_PID ]] && return 0
    if ! pid_alive "$FOXGLOVE_PID"; then
        FOXGLOVE_PID=""
        return 0
    fi
    log "停止 foxglove_bridge (pid $FOXGLOVE_PID)"
    signal_pid "$FOXGLOVE_PID" INT
    if ! wait_exit "$FOXGLOVE_PID" 5; then
        signal_pid "$FOXGLOVE_PID" TERM
        wait_exit "$FOXGLOVE_PID" 5 || warn "foxglove_bridge 未退出，请手动检查"
    fi
    FOXGLOVE_PID=""
}

# -----------------------------------------------------------------------------
# start
# -----------------------------------------------------------------------------
start_children() {
    log "启动 SLAM launch"
    setsid ros2 launch slam_debug_recorder slam_debug.launch.py \
        "robot_namespace:=$NAMESPACE" \
        "use_sim_time:=false" \
        "lio_config:=$CFG_LIO_CONFIG" \
        "fusion_config:=$CFG_FUSION_CONFIG" \
        "start_recorder:=false" \
        "use_mid360:=$CFG_USE_MID360" \
        "use_rviz:=false" \
        "publish_static_lidar_tf:=true" \
        ${CFG_PARAMS_FILE:+"params_file:=$CFG_PARAMS_FILE"} \
        ${CFG_MID360_CONFIG:+"mid360_config:=$CFG_MID360_CONFIG"} \
        >> "$SESSION_DIR/log/fast_lio.log" 2>&1 < /dev/null &
    LAUNCH_PID=$!

    log "启动 slam_debug_recorder"
    setsid ros2 run slam_debug_recorder slam_debug_recorder --ros-args \
        -p "output_dir:=$SESSION_DIR/csv" \
        -p "namespace:=$NAMESPACE" \
        -p "sport_topic:=$CFG_SPORTMODESTATE_TOPIC" \
        -p "csv_max_mb:=$CFG_CSV_MAX_MB" \
        >> "$SESSION_DIR/log/recorder.log" 2>&1 < /dev/null &
    RECORDER_PID=$!

    log "启动 rosbag record -> $BAG_PATH"
    local topics=()
    local topic
    for topic in $CFG_BAG_TOPICS; do
        topic=${topic//\{ns\}/$NAMESPACE}
        topic=${topic//\{sport_topic\}/$CFG_SPORTMODESTATE_TOPIC}
        topic=${topic//\/\//\/}
        topics+=("$topic")
    done
    setsid ros2 bag record -o "$BAG_PATH" --storage sqlite3 "${topics[@]}" \
        >> "$SESSION_DIR/log/bag.log" 2>&1 < /dev/null &
    BAG_PID=$!

    sleep 1
    local entry name pid
    for entry in "launch:$LAUNCH_PID" "recorder:$RECORDER_PID" "bag:$BAG_PID"; do
        name=${entry%%:*}
        pid=${entry##*:}
        if ! pid_alive "$pid"; then
            local log_name=$name
            [[ $name == launch ]] && log_name=fast_lio
            warn "$name 启动后立即退出，请查看 $SESSION_DIR/log/$log_name.log"
        fi
    done
}

wait_for_required_topics() {
    local required=$CFG_REQUIRED_TOPICS
    [[ -z $required ]] && return 0
    local timeout=${CFG_READINESS_TIMEOUT_S:-20}
    local deadline=$((SECONDS + timeout))
    local missing topic
    log "等待 SLAM 必需话题（最多 ${timeout}s）"
    while (( SECONDS < deadline )); do
        local visible
        visible=$(timeout 10 ros2 topic list --no-daemon --spin-time 1 2>/dev/null || true)
        missing=""
        for topic in $required; do
            topic=${topic//\{ns\}/$NAMESPACE}
            topic=${topic//\/\//\/}
            grep -qxF "$topic" <<<"$visible" || missing="$missing $topic"
        done
        if [[ -z $missing ]]; then
            printf '%s\n' "$visible" > "$SESSION_DIR/meta/topics_at_start.txt"
            log "SLAM 话题已就绪"
            return 0
        fi
        sleep 1
    done
    printf '%s\n' "missing:$missing" > "$SESSION_DIR/meta/topics_at_start.txt"
    STOP_REQUESTED=1
    STOP_REASON="启动 ${timeout}s 后仍未发现话题:$missing"
    return 1
}

monitor() {
    local start=$SECONDS
    local next_watchdog=$SECONDS
    local watchdog_log="$SESSION_DIR/log/watchdog.log"
    echo "[$(date -Is)] monitor start launch=$LAUNCH_PID recorder=$RECORDER_PID bag=$BAG_PID" \
        >> "$watchdog_log"

    while (( ! STOP_REQUESTED )); do
        local entry name pid
        for entry in "launch:$LAUNCH_PID" "recorder:$RECORDER_PID" "bag:$BAG_PID"; do
            name=${entry%%:*}
            pid=${entry##*:}
            if [[ -n $pid ]] && ! pid_alive "$pid"; then
                STOP_REQUESTED=1
                STOP_REASON="$name 进程已退出（pid $pid）"
                FAILED_NODE=$name
                break
            fi
        done
        (( STOP_REQUESTED )) && break

        if [[ -n $DRIVER_PID ]] && ! pid_alive "$DRIVER_PID"; then
            warn "go2w_driver 已退出；录制继续，机器人应已停止运动"
            DRIVER_PID=""
        fi
        if [[ -n $FOXGLOVE_PID ]] && ! pid_alive "$FOXGLOVE_PID"; then
            warn "foxglove_bridge 已退出；录制继续"
            FOXGLOVE_PID=""
        fi

        if [[ -n $DURATION && $DURATION =~ ^[0-9]+$ ]] && (( SECONDS - start >= DURATION )); then
            STOP_REQUESTED=1
            STOP_REASON="达到 --duration=${DURATION}s"
        fi
        (( STOP_REQUESTED )) && break

        if (( SECONDS >= next_watchdog )); then
            echo "[$(date -Is)] alive launch=$LAUNCH_PID recorder=$RECORDER_PID bag=$BAG_PID" \
                >> "$watchdog_log"
            next_watchdog=$((SECONDS + CFG_WATCHDOG_INTERVAL_S))
        fi
        sleep 1
    done
    echo "[$(date -Is)] monitor stop reason=${STOP_REASON:-none}" >> "$watchdog_log"
}

finalize() {
    local exit_code=$1
    write_ptp_log
    write_rosbag_info || true
    write_readme
    {
        echo "stopped_at: $(date -Is)"
        echo "reason: ${STOP_REASON:-unknown}"
        echo "failed_node: ${FAILED_NODE:-none}"
        echo "duration_s: $(( $(date +%s) - START_EPOCH ))"
    } > "$SESSION_DIR/meta/stop_reason.txt"
    rm -f "$STATE_FILE"
    local size
    size=$(du -sh "$SESSION_DIR" 2>/dev/null | awk '{print $1}')
    log "记录结束（${STOP_REASON:-unknown}）"
    log "会话目录: $SESSION_DIR (${size:-unknown})"
    log "回放:  ros2 bag play \"$BAG_PATH\""
    log "分析:  /usr/bin/python3 \"$WS/tools/analyze_debug.py\" \"$SESSION_DIR/csv\""
    return "$exit_code"
}

cmd_start() {
    setup_ros
    resolve_paths
    ensure_no_session

    [[ -n $DURATION && ! $DURATION =~ ^[0-9]+$ ]] &&
        fail "--duration 必须是秒数: $DURATION"
    [[ -n $CFG_MIN_FREE_GB && ! $CFG_MIN_FREE_GB =~ ^[0-9]+$ ]] &&
        fail "min_free_gb 必须是整数: $CFG_MIN_FREE_GB"
    [[ $CFG_FOXGLOVE_PORT =~ ^[0-9]+$ ]] ||
        fail "foxglove_port 必须是整数: $CFG_FOXGLOVE_PORT"

    log "前置检查开始（skip=${SKIP_LIST:-none}）"
    maybe_start_ptp || true
    run_check packages check_packages
    run_check ptp check_ptp
    run_check ethtool check_ethtool
    run_check disk check_disk
    run_check yaml check_lio_yaml
    run_check sportmodestate check_sport_topic
    run_check nodes check_no_conflict_nodes

    create_session
    build_commands
    write_config_snapshot
    write_git_commit
    write_env
    write_ethtool_snapshot
    write_launch_snapshot

    trap 'STOP_REQUESTED=1; STOP_REASON="收到 SIGINT"' INT
    trap 'STOP_REQUESTED=1; STOP_REASON="收到 SIGTERM"' TERM

    start_children
    start_driver || true
    start_foxglove || true
    if cfg_bool "$CFG_RVIZ"; then
        start_view || true
    fi
    save_state

    if ! wait_for_required_topics; then
        warn "$STOP_REASON"
    fi

    if (( ! STOP_REQUESTED )); then
        log "记录中：purpose=${PURPOSE} namespace=$NAMESPACE bag=$BAG_PATH"
        log "停止：Ctrl+C 或 ./debug_record.sh stop"
    fi

    monitor

    trap '' INT TERM
    stop_driver
    stop_bag
    stop_recorder
    stop_foxglove
    stop_view
    stop_launch
    local code=0
    [[ -n $FAILED_NODE ]] && code=3
    finalize "$code"
    exit "$code"
}

# -----------------------------------------------------------------------------
# stop / status
# -----------------------------------------------------------------------------
cmd_stop() {
    if ! load_state; then
        log "没有进行中的记录会话（$STATE_FILE 不存在）"
        return 0
    fi
    if pid_alive "${SCRIPT_PID:-0}"; then
        log "请求会话优雅停止: $SESSION_DIR (pid $SCRIPT_PID)"
        kill -s TERM "$SCRIPT_PID" 2>/dev/null
        local deadline=$((SECONDS + ${CFG_STOP_TIMEOUT_S:-30} + 60))
        while [[ -f $STATE_FILE ]] && pid_alive "$SCRIPT_PID"; do
            (( SECONDS >= deadline )) && break
            sleep 1
        done
        if [[ -f $STATE_FILE ]]; then
            warn "会话进程仍在收尾（pid $SCRIPT_PID 存活）；请稍后重试 status"
            return 1
        fi
        log "会话已停止: $SESSION_DIR"
        return 0
    fi

    warn "启动进程已退出（上次可能异常结束），按记录状态收尾: $SESSION_DIR"
    setup_ros
    data_root_from_state
    trap '' INT TERM
    stop_driver
    stop_bag
    stop_recorder
    stop_foxglove
    stop_view
    stop_launch
    finalize 0
}

data_root_from_state() {
    DATA_ROOT=${DATA_ROOT:-$(dirname "${RUN_DIR:-$HOME/slam_debug_data/.run}")}
    CFG_STOP_TIMEOUT_S=${CFG_STOP_TIMEOUT_S:-30}
    [[ -z $START_EPOCH ]] && START_EPOCH=$(date +%s)
    [[ -z $PURPOSE ]] && PURPOSE=unspecified
    [[ -z $CFG_PTP_SERVICE ]] && CFG_PTP_SERVICE=ptp4l-master.service
}

cmd_status() {
    if ! load_state; then
        log "没有进行中的记录会话"
        return 0
    fi
    local elapsed=$(( $(date +%s) - ${START_EPOCH:-$(date +%s)} ))
    local size
    size=$(du -sh "${SESSION_DIR:-$DATA_ROOT}" 2>/dev/null | awk '{print $1}')
    log "会话: ${SESSION_DIR:-unknown}"
    log "purpose: ${PURPOSE:-unspecified}  namespace: ${NAMESPACE:-unknown}"
    log "已运行: ${elapsed}s  大小: ${size:-unknown}"
    local entry name pid state
    for entry in "launch:$LAUNCH_PID" "recorder:$RECORDER_PID" "bag:$BAG_PID" \
                 "driver:$DRIVER_PID" "foxglove:$FOXGLOVE_PID" "view:$VIEW_PID"; do
        name=${entry%%:*}
        pid=${entry##*:}
        if [[ -z $pid ]]; then
            log "  $name: not running"
            continue
        fi
        if pid_alive "$pid"; then state=alive; else state=dead; fi
        log "  $name: pid=$pid $state"
    done
    log "停止: ./debug_record.sh stop"
}

cmd_view() {
    if ! load_state; then
        fail "没有进行中的记录会话；请先 ./debug_record.sh start（可加 --rviz）"
    fi
    if [[ -n $RVIZ_CONFIG_OVERRIDE ]]; then
        CFG_RVIZ_CONFIG=$(expand_path "$RVIZ_CONFIG_OVERRIDE")
    fi
    if [[ -n $NX_ENV_OVERRIDE ]]; then
        CFG_USE_NX_ENV=$NX_ENV_OVERRIDE
    fi
    if ! pid_alive "${LAUNCH_PID:-}" && ! pid_alive "${RECORDER_PID:-}"; then
        fail "会话进程已退出，没有可显示的 SLAM 数据；请先 start 新会话"
    fi
    if pid_alive "${VIEW_PID:-}"; then
        log "RViz 已在运行 (pid $VIEW_PID)"
        return 0
    fi
    setup_ros
    resolve_view_config
    export ROS_HOME="$SESSION_DIR/log/ros_home"
    export ROS_LOG_DIR="$SESSION_DIR/log/ros_log"
    mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
    if ! start_view; then
        fail "RViz 启动失败（配置: ${CFG_RVIZ_CONFIG:-none}）"
    fi
    printf 'VIEW_PID=%q\n' "$VIEW_PID" >> "$STATE_FILE"
    log "位姿视图已连接会话: $SESSION_DIR"
}

# -----------------------------------------------------------------------------
# entry point
# -----------------------------------------------------------------------------
COMMAND=${1:-help}
if (( $# > 0 )); then
    shift
fi

while (( $# > 0 )); do
    case "$1" in
        --config) CONFIG_OVERRIDE=$2; shift 2 ;;
        --data-root) DATA_ROOT_OVERRIDE=$2; shift 2 ;;
        --purpose) PURPOSE=$2; shift 2 ;;
        --namespace) NS_OVERRIDE=$2; shift 2 ;;
        --duration) DURATION=$2; shift 2 ;;
        --force) FORCE=1; shift ;;
        --skip-checks) SKIP_CHECKS=$2; shift 2 ;;
        --rviz) RVIZ_OVERRIDE=true; shift ;;
        --no-rviz) RVIZ_OVERRIDE=false; shift ;;
        --rviz-config) RVIZ_CONFIG_OVERRIDE=$2; shift 2 ;;
        --with-driver) WITH_DRIVER_OVERRIDE=true; shift ;;
        --with-foxglove) WITH_FOXGLOVE_OVERRIDE=true; shift ;;
        --foxglove-port) FOXGLOVE_PORT_OVERRIDE=$2; shift 2 ;;
        --start-ptp) START_PTP_OVERRIDE=true; shift ;;
        --nx-env) NX_ENV_OVERRIDE=true; shift ;;
        --all) ALL_OVERRIDE=1; shift ;;
        --min-free-gb) MIN_FREE_OVERRIDE=$2; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) fail "未知参数: $1（--help 查看用法）" ;;
    esac
done

if [[ -n $CONFIG_OVERRIDE ]]; then
    CONFIG_FILE=$(expand_path "$CONFIG_OVERRIDE")
fi

case "$COMMAND" in
    start)
        load_config
        cmd_start
        ;;
    stop)
        load_config
        cmd_stop
        ;;
    view)
        load_config
        cmd_view
        ;;
    status)
        load_config
        cmd_status
        ;;
    help|-h|--help)
        usage
        ;;
    *)
        usage
        fail "未知命令: $COMMAND"
        ;;
esac
