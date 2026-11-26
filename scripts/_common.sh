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
  # 轉發腳本使用的環境變數（docker compose exec 不會自動帶入宿主機環境）
  local env_flags=() v
  for v in ARM_TYPE EFFECTOR_TYPE PROBE_ROBOT PROBE_TOOL PROBE_SCENE; do
    if [ -n "${!v:-}" ]; then env_flags+=(-e "$v=${!v}"); fi
  done
  # shellcheck disable=SC2086
  exec docker compose exec $tty_flag ${env_flags[@]+"${env_flags[@]}"} "$COMPOSE_SERVICE" bash -lc "/ws/scripts/${script_name} ${args}"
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

# 等待背景演示（sim.sh --detach）就緒：move_group 印出 "You can start planning now"。
# 用法：wait_sim_ready [秒數]；啟動行程結束或逾時則印出日誌尾端並回傳 1。
wait_sim_ready() {
  local timeout="${1:-90}" pid_file=/ws/log/sim/sim.pid sim_log=/ws/log/sim/sim.log i
  for i in $(seq 1 $((timeout * 2))); do
    if grep -q "You can start planning now" "$sim_log" 2>/dev/null; then return 0; fi
    if [ -f "$pid_file" ] && ! kill -0 "$(cat "$pid_file")" 2>/dev/null; then
      err "演示啟動失敗（launch 行程已結束），日誌尾端："; tail -20 "$sim_log" >&2; return 1
    fi
    sleep 0.5
  done
  err "等待演示就緒逾時（${timeout}s），日誌尾端："; tail -20 "$sim_log" >&2; return 1
}

log() { echo -e "\033[1;34m[piper]\033[0m $*"; }
err() { echo -e "\033[1;31m[piper]\033[0m $*" >&2; }
