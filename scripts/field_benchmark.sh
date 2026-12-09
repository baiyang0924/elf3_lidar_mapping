#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
dest="$ROOT/evidence/private/benchmark-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$dest"
export PYTHONUNBUFFERED=1
for item in 'lio aft_mapped_to_init' 'gicp map_points' 'planning path_checked' 'panel pose'; do
  read -r key name <<< "$item"
  (timeout 35 ros2 topic hz "/elf3_map/$name" --window 100 > "$dest/$key.log" 2>&1 || true) &
done
(top -b -d 1 -n 30 -w 180 > "$dest/resources.log") &
wait
echo "接收频率与进程资源记录在 $dest"
