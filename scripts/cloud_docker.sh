#!/usr/bin/env bash
# [Claude Code Cloud / 無 ROS apt 來源的 Linux] 以 Docker Hub 的 MoveIt 2 映像做虛擬驗收。
#
# 雲端（2026-11-26 實測）：packages.ros.org 與各 ROS apt 鏡像站被網路政策擋下，但 Docker Hub 可達、dockerd 已安裝。
# 映像 moveit/moveit2:humble-release（Ubuntu 22.04 + ROS 2 Humble + MoveIt 2.5.9 + ros2_control 2.54.0，amd64）
# 已含 agx_arm_ros / pcb_probe 需要的套件；容器以 --network none 執行（不需要也不允許對外連線），倉庫掛載到 /ws。
#
#   bash scripts/cloud_docker.sh up          啟動 dockerd（若未執行）、拉映像、建立 / 啟動容器 piper_cloud
#   bash scripts/cloud_docker.sh build       容器內 colcon build --symlink-install
#   bash scripts/cloud_docker.sh test [參數]  容器內 ./scripts/probe_test.sh（unit + P1–P7 + S1–S8 + T1–T9）
#   bash scripts/cloud_docker.sh exec '<命令>'  容器內執行（login shell，已 source ROS 與 /ws/install）
#   bash scripts/cloud_docker.sh stop        停止容器（不刪除）
#
# 與 Mac 正式環境（docker/Dockerfile，arm64，MoveIt 2.5.10）的差異：版本略舊（moveit_msgs 2.2.1 沒有
# GetCartesianPath 速度比例欄位 → pcb_probe 自動改用 chunked 直線路徑）、沒有 noVNC / RViz 顯示、沒有 pyAgxArm。
# 結果屬「雲端虛擬驗證」，正式驗收仍以 Mac 容器 ./scripts/probe_test.sh 為準。
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${PIPER_CLOUD_IMAGE:-moveit/moveit2:humble-release}"
NAME="${PIPER_CLOUD_CONTAINER:-piper_cloud}"
log() { echo -e "\033[1;34m[cloud-docker]\033[0m $*"; }

ensure_dockerd() {
  if docker info >/dev/null 2>&1; then return 0; fi
  command -v dockerd >/dev/null || { echo "沒有 dockerd" >&2; exit 1; }
  log "啟動 dockerd（日誌 $REPO/log/dockerd.log）"
  mkdir -p "$REPO/log"
  (dockerd >"$REPO/log/dockerd.log" 2>&1 &)
  for _ in $(seq 1 30); do docker info >/dev/null 2>&1 && return 0; sleep 1; done
  echo "dockerd 啟動逾時" >&2; exit 1
}

in_box() { docker exec "$NAME" bash -lc "cd /ws && source /opt/ros/humble/setup.bash && { [ -f install/setup.bash ] && source install/setup.bash || true; } && $1"; }

case "${1:-}" in
  up)
    ensure_dockerd
    docker image inspect "$IMAGE" >/dev/null 2>&1 || { log "docker pull $IMAGE"; docker pull "$IMAGE"; }
    if docker container inspect "$NAME" >/dev/null 2>&1; then
      docker start "$NAME" >/dev/null
    else
      docker run -d --name "$NAME" --network none --shm-size 1g \
        -e LC_NUMERIC=en_US.UTF-8 -e ROS_LOCALHOST_ONLY=1 -e PIPER_IN_CONTAINER=1 \
        -v "$REPO:/ws" -w /ws "$IMAGE" sleep infinity >/dev/null
    fi
    log "容器 $NAME 已啟動（$(docker image inspect "$IMAGE" --format '{{index .RepoDigests 0}}')）"
    in_box 'dpkg -l | grep -E "ros-humble-(moveit-ros-move-group|moveit-msgs|controller-manager) " | awk "{print \$2, \$3}"' ;;
  build)
    in_box 'colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers console_cohesion+' ;;
  test)
    shift; in_box "./scripts/probe_test.sh $*" ;;
  exec)
    shift; in_box "$*" ;;
  stop)
    docker stop "$NAME" >/dev/null && log "已停止 $NAME" ;;
  *)
    sed -n '2,20p' "$0"; exit 2 ;;
esac
