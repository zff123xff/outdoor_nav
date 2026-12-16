#!/usr/bin/env bash
set -eo pipefail
ns="/${1:?robot namespace required}"
[[ "$ns" =~ ^/[[:alnum:]_]+$ ]] || exit 2
root="$(cd "$(dirname "$0")/.." && pwd)"
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
source "$root/install/local_setup.bash"
out="${2:-teb-$(date +%Y%m%d-%H%M%S)}"
mkdir "$out"
ros2 topic list --no-daemon --spin-time 5 > "$out/topics.txt"
ros2 topic info "$ns/cmd_vel" -v > "$out/output.txt"
topics=(/tf /tf_static /rosout)
for suffix in odom global_path teb_global_plan teb_local_plan teb_poses teb_markers teb_feedback local_costmap/costmap local_costmap/published_footprint cmd_vel_nav_raw cmd_vel_nav cmd_vel_remote cmd_vel navigation/localization_ready navigation/task_active follow_path/_action/status follow_path/_action/feedback; do
  topics+=("$ns/$suffix")
done
exec ros2 bag record --include-hidden-topics -o "$out/bag" "${topics[@]}"
