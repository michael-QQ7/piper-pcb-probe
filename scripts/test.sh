#!/usr/bin/env bash
# [宿主機或容器] 單臂虛擬驗證：若演示未啟動則以 headless 方式啟動，執行 tests/sim/verify_single_arm.py，
# 結束後只關閉本腳本啟動的演示。報告輸出至 /ws/log/test/。
#   ./scripts/test.sh            執行虛擬驗證
#   ./scripts/test.sh --colcon   另外執行 colcon test（官方套件的 lint 測試）
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
source_ros

run_colcon=0
for a in "$@"; do
  case "$a" in
    --colcon) run_colcon=1 ;;
    *) err "未知參數 $a"; exit 2 ;;
  esac
done

cd /ws
OUT=/ws/log/test
mkdir -p "$OUT"
stamp="$(date +%Y%m%d-%H%M%S)"
started=0

# 以行程判斷（ros2 daemon 的節點快取在演示剛停止時仍會列出 /move_group）
if pgrep -f "moveit_ros_move_group/move_group" >/dev/null; then
  log "偵測到演示已在執行，直接驗證（RViz 中可看到手臂移動）"
else
  log "啟動 headless 演示"
  /ws/scripts/sim.sh --detach --headless
  started=1
fi
cleanup() { if [ "$started" -eq 1 ]; then /ws/scripts/sim.sh --stop; fi; }
trap cleanup EXIT

rc=0
python3 /ws/tests/sim/verify_single_arm.py --report "$OUT/sim_verify_${stamp}.json" || rc=$?
log "報告：log/test/sim_verify_${stamp}.json"

if [ "$run_colcon" -eq 1 ]; then
  log "colcon test"
  colcon test --event-handlers console_cohesion+ || true
  colcon test-result --verbose | tail -20 || rc=1
fi
exit "$rc"
