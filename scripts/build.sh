#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$ROOT"
[[ ${ROS_DISTRO:-} == humble ]] || { echo '请加载 ROS 2 Humble'; exit 2; }
python3 -m venv --system-site-packages .venv-linux
source .venv-linux/bin/activate
python -m pip install -r requirements.txt
# 通过当前解释器启动 colcon，使节点入口能加载本工程隔离环境中的依赖。
python -c 'from colcon_core.command import main; import sys; sys.exit(main())' build --base-paths src --packages-select elf3_map
python -m pytest -q
