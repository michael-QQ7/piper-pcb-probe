#!/usr/bin/env bash
# [宿主機] 進入 ros 容器的互動 shell（已 source ROS 與 /ws/install）。
source "$(dirname "$0")/_common.sh"
cd "$WS_HOST_DIR"
exec docker compose exec "$COMPOSE_SERVICE" bash -l
