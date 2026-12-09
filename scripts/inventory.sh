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
} > "$out" 2>&1
python3 "$ROOT/scripts/interfaces.py" "$out" "$ROOT/docs/environment.md"
echo "接口表写入 docs/environment.md，原始采样仅存 evidence/private/"
