#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
command -v ros2 >/dev/null || { echo '需要先加载 ROS 2 环境'; exit 1; }
mkdir -p "$ROOT/evidence/private"
chmod 700 "$ROOT/evidence/private"
umask 077
out=$(mktemp "$ROOT/evidence/private/inventory.XXXXXX")
{
  date --iso-8601=seconds
  echo "ROS_DISTRO=${ROS_DISTRO:-未知} ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  uname -srm
  ip -br address
  ip neigh
  if [[ -f "${ELF3_LIVOX_CONFIG:-}" ]]; then cat "$ELF3_LIVOX_CONFIG"; fi
  lscpu
  free -m
  ps -eo comm,pcpu,rss --sort=-pcpu | head -20 || true
  ros2 topic list -t
  timeout 6 ros2 run tf2_ros tf2_monitor || true
  timeout 4 ros2 topic echo --once --qos-reliability best_effort "${ELF3_JOINT_TOPIC:-/joint_states}" || true
} > "$out" 2>&1
(cd "$ROOT/evidence/private" && timeout 15 ros2 run tf2_tools view_frames >> "$out" 2>&1) || true
export PYTHONUNBUFFERED=1
python3 "$ROOT/scripts/interfaces.py" "$out" "$ROOT/docs/environment.md"
echo "接口表写入 docs/environment.md，原始采样仅存 evidence/private/"
