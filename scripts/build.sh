#!/usr/bin/env bash
# [宿主機或容器] 檢查依賴並以 colcon 編譯 /ws/src。
#   ./scripts/build.sh                    全部編譯
#   ./scripts/build.sh --packages-select agx_arm_moveit   其餘參數直接傳給 colcon build
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
cd /ws
set +u; source /opt/ros/humble/setup.bash; set -u
export LC_NUMERIC=en_US.UTF-8

log "rosdep 依賴檢查（warehouse_ros_mongo 在 humble arm64 無套件，只在 db:=true 時使用，略過）"
if ! rosdep check --from-paths src --ignore-src --rosdistro humble \
      --skip-keys "warehouse_ros_mongo" ; then
  err "rosdep 回報缺少依賴；請把缺少的 apt 套件加入 docker/Dockerfile 後重建鏡像"
  exit 1
fi

log "colcon build"
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --event-handlers console_cohesion+ \
  "$@"
log "完成。新 shell 會自動 source /ws/install/setup.bash"
