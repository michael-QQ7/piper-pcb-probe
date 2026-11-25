#!/usr/bin/env bash
# [宿主機] 建置（若需要）並啟動 ros 容器與 noVNC，完成後印出瀏覽器網址。
#   ./scripts/up.sh            啟動（鏡像不存在時自動建置）
#   ./scripts/up.sh --build    強制重新建置鏡像後啟動
source "$(dirname "$0")/_common.sh"
if in_container; then err "請在 Mac 宿主機執行"; exit 1; fi
cd "$WS_HOST_DIR"
if [ "${1:-}" = "--build" ]; then
  docker compose build "$COMPOSE_SERVICE"
fi
docker compose up -d "$COMPOSE_SERVICE"
log "等待 noVNC (127.0.0.1:6080) 就緒…"
for _ in $(seq 1 60); do
  if curl -fs -o /dev/null http://127.0.0.1:6080/vnc.html; then
    log "容器已啟動"
    log "RViz / 桌面：http://localhost:6080/vnc.html?autoconnect=1&resize=remote"
    exit 0
  fi
  sleep 1
done
err "noVNC 60 秒內未就緒，請檢查：docker compose logs ros"
exit 1
