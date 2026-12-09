#!/usr/bin/env bash
# 只加载本地配置，域号按现场确认。
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/.env" ]]; then set -a; source "$ROOT/.env"; set +a; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-22}"
if [[ -f /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -n "${ELF3_VENDOR_SETUP:-}" ]]; then source "$ELF3_VENDOR_SETUP"; fi
if [[ -f "$ROOT/install/setup.bash" ]]; then source "$ROOT/install/setup.bash"; fi
