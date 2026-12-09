#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
[[ ! -f "$ROOT/.venv-linux/bin/activate" ]] || source "$ROOT/.venv-linux/bin/activate"
dest="$ROOT/evidence/private/benchmark-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$dest"
export PYTHONUNBUFFERED=1
python3 "$ROOT/scripts/ros_rates.py" --seconds 30 --output "$dest/rates.json" &
for item in 'lio aft_mapped_to_init' 'gicp map_points' 'planning path_checked' 'panel pose'; do
  read -r key name <<< "$item"
  (timeout 35 ros2 topic hz "/elf3_map/$name" --window 100 > "$dest/$key.log" 2>&1 || true) &
done
(top -b -d 1 -n 30 -w 180 > "$dest/resources.log") &
wait
[[ -s "$dest/rates.json" ]] || { echo '未生成结构化测频记录'; exit 1; }
echo "接收频率与进程资源记录在 $dest"
