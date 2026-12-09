#!/usr/bin/env bash
# 在独立依赖目录构建固定版本，不调用厂商清理工作区的 build.sh。
set -eo pipefail
source "$(dirname "$0")/env.sh"
deps="$ROOT/.work/humble-deps"
mkdir -p "$deps"; cd "$deps"
fetch() {
  local name="$1" url="$2" rev="$3"
  if [[ ! -d "$name/.git" ]]; then git init -q "$name"; git -C "$name" remote add origin "$url"; fi
  if [[ "$(git -C "$name" rev-parse HEAD 2>/dev/null || true)" != "$rev" ]]; then
    git -C "$name" fetch --depth 1 origin "$rev"
    git -C "$name" checkout --detach FETCH_HEAD
  fi
}
fetch nav https://github.com/bxirobotics/bxi_nav.git be78c46ff004c936ef0feb2d9d4084c29420cfb3
fetch frontier https://github.com/robo-friends/m-explore-ros2.git 5582e7dd810e66c720f318f9c0fc0c89a6737d7c
cmake -S nav/src/Livox_SDK2 -B sdk-build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$deps/sdk"
cmake --build sdk-build --parallel 2
cmake --install sdk-build
# 只在依赖副本中选择厂商随包提供的 ROS 2 清单。
driver="$deps/nav/src/livox_ros_driver2"
cp "$driver/package_ROS2.xml" "$driver/package.xml"
export CMAKE_PREFIX_PATH="$deps/sdk:${CMAKE_PREFIX_PATH:-}"
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --executor sequential --base-paths "$driver" "$deps/nav/src/Point-LIO" "$deps/frontier/explore" \
  --packages-select livox_ros_driver2 point_lio explore_lite \
  --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DBUILD_TESTING=OFF
echo "在 .env 填入 ELF3_VENDOR_SETUP='$deps/install/setup.bash'"
