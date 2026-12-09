#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
case "$1" in
 record)
  topics=("${ELF3_LIDAR_TOPIC:-/livox/lidar}" "${ELF3_IMU_TOPIC:-/livox/imu}" "${ELF3_JOINT_TOPIC:-/joint_states}" /tf /tf_static)
  for topic in "${ELF3_BODY_IMU:-}" "${ELF3_BATTERY:-}" "${ELF3_DEPTH_TOPIC:-}"; do [[ -z "$topic" ]] || topics+=("$topic"); done
  mkdir -p "$ROOT/runs"; exec ros2 bag record -o "$ROOT/runs/bag-$(date +%Y%m%d-%H%M%S)" "${topics[@]}" ;;
 play)
  # 白名单回放使含历史控制指令的包也只回放传感器。
  topics=("${ELF3_LIDAR_TOPIC:-/livox/lidar}" "${ELF3_IMU_TOPIC:-/livox/imu}" "${ELF3_JOINT_TOPIC:-/joint_states}" /tf /tf_static)
  for topic in "${ELF3_BODY_IMU:-}" "${ELF3_BATTERY:-}" "${ELF3_DEPTH_TOPIC:-}"; do [[ -z "$topic" ]] || topics+=("$topic"); done
  exec ros2 bag play "$2" --clock --topics "${topics[@]}" ;;
 *) echo '用法：bag.sh record 或 bag.sh play 包目录'; exit 2 ;;
esac
