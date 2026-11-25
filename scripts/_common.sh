#!/usr/bin/env bash
# 共用函式：腳本可在 Mac 宿主機或 ros 容器內執行。
# 在宿主機執行時，自動轉發到 compose 服務 ros 內的 /ws/scripts/<同名腳本>。
set -euo pipefail

WS_HOST_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_SERVICE="${COMPOSE_SERVICE:-ros}"

in_container() { [ -f /.dockerenv ] || [ -n "${PIPER_IN_CONTAINER:-}" ]; }

# 用法：forward_to_container "$0" "$@"
forward_to_container() {
  local script_name
  script_name="$(basename "$1")"; shift
  if in_container; then return 0; fi
  local tty_flag="-T"
  if [ -t 0 ] && [ -t 1 ]; then tty_flag=""; fi
  cd "$WS_HOST_DIR"
  if ! docker compose ps --status running --services 2>/dev/null | grep -qx "$COMPOSE_SERVICE"; then
    echo "[piper] 容器未執行，先執行 scripts/up.sh" >&2
    exit 1
  fi
  local args=""
  if [ "$#" -gt 0 ]; then args="$(printf '%q ' "$@")"; fi
  # shellcheck disable=SC2086
  exec docker compose exec $tty_flag "$COMPOSE_SERVICE" bash -lc "/ws/scripts/${script_name} ${args}"
}

source_ros() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  if [ -f /ws/install/setup.bash ]; then
    # shellcheck disable=SC1091
    source /ws/install/setup.bash
  fi
  set -u
  export LC_NUMERIC=en_US.UTF-8
  export DISPLAY="${DISPLAY:-:1}"
}

log() { echo -e "\033[1;34m[piper]\033[0m $*"; }
err() { echo -e "\033[1;31m[piper]\033[0m $*" >&2; }
