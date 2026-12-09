#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$ROOT"
[[ -f .venv-linux/bin/activate ]] && source .venv-linux/bin/activate
mode="${1:-demo}"
if [[ $# -gt 0 ]]; then shift; fi
if [[ $mode == demo ]]; then
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ELF3_TEST_DOMAIN:-197}" ELF3_ALLOW_MOTION=0
fi
if [[ $mode == demo && -z "${ELF3_MODEL:-}" ]]; then
  export ELF3_MODEL="$ROOT/models/elf3_dof31_head1/elf3_dof31_head1.urdf"
  [[ -f "$ELF3_MODEL" ]] || python3 scripts/fetch_model.py
fi
mkdir -p runs
export ROS_LOG_DIR="$ROOT/runs/ros-$(date +%Y%m%d-%H%M%S)-$$"
exec ros2 launch elf3_map mapping.launch.py mode:="$mode" output:="$ROOT/runs" "$@"
