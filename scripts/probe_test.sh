#!/usr/bin/env bash
# [宿主機或容器] 第二階段驗收：PCB 單測點探針任務 + 第一階段 T1–T9 回歸。全部虛擬 mock，不連真機。
#   ./scripts/probe_test.sh            1) pcb_probe 單元測試（pytest，純幾何 / 設定檔）
#                                      2) 啟動 headless 探針工作站 → tests/sim/verify_probe_task.py（P1–P7）→ 關閉
#                                      3) ./scripts/test.sh：預設設定（無探針、無場景）下的原有 T1–T9
#   ./scripts/probe_test.sh --rviz     步驟 2 開 RViz（可在 noVNC 觀看）
#   ./scripts/probe_test.sh --skip-base  不跑步驟 3
# 需要乾淨環境：若已有演示在執行，請先 ./scripts/sim.sh --stop。
# 報告：log/test/probe_unit_<時間>.xml、log/test/probe_verify_<時間>.json（工作站日誌 probe_sim_<時間>.log）、
#       log/test/sim_verify_<時間>.json
# 環境變數：PROBE_ROBOT（預設 piper_x）
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
source_ros

headless=(--headless); run_base=1
for a in "$@"; do
  case "$a" in
    --rviz) headless=() ;;
    --skip-base) run_base=0 ;;
    *) err "未知參數 $a"; exit 2 ;;
  esac
done

cd /ws
OUT=/ws/log/test
mkdir -p "$OUT"
stamp="$(date +%Y%m%d-%H%M%S)"
robot="${PROBE_ROBOT:-piper_x}"

if pgrep -f "moveit_ros_move_group/move_group" >/dev/null; then
  err "已有演示在執行；驗收需要乾淨環境（TCP / 場景由本腳本設定）。先 ./scripts/sim.sh --stop"; exit 1
fi

declare -A status
log "== 1/3 單元測試（pcb_probe：幾何、設定檔）"
if python3 -m pytest -q src/pcb_probe/test --junitxml="$OUT/probe_unit_${stamp}.xml"; then status[unit]=PASS; else status[unit]=FAIL; fi

log "== 2/3 探針任務驗收（robot=${robot}）"
: > /ws/log/sim/sim.log 2>/dev/null || true
PROBE_ROBOT="$robot" /ws/scripts/sim.sh --probe --detach ${headless[@]+"${headless[@]}"}
trap '/ws/scripts/sim.sh --stop >/dev/null 2>&1 || true' EXIT
if wait_sim_ready 90 && \
   python3 /ws/tests/sim/verify_probe_task.py --robot "$robot" --report "$OUT/probe_verify_${stamp}.json"; then
  status[probe]=PASS; else status[probe]=FAIL; fi
cp /ws/log/sim/sim.log "$OUT/probe_sim_${stamp}.log" 2>/dev/null || true
/ws/scripts/sim.sh --stop
trap - EXIT
# 等行程完全結束，避免 test.sh 誤判為「演示已在執行」
for _ in $(seq 1 40); do pgrep -f "moveit_ros_move_group/move_group" >/dev/null || break; sleep 0.5; done

if [ "$run_base" -eq 1 ]; then
  log "== 3/3 第一階段回歸 T1–T9（預設設定 arm_type=${ARM_TYPE:-piper_x}，無探針）"
  if /ws/scripts/test.sh; then status[base]=PASS; else status[base]=FAIL; fi
else
  status[base]=SKIP
fi

log "== 結果：單元測試 ${status[unit]}，探針驗收 ${status[probe]}，T1–T9 ${status[base]}"
log "報告：log/test/probe_unit_${stamp}.xml、log/test/probe_verify_${stamp}.json、log/test/sim_verify_*.json（最新一份）"
for k in unit probe base; do
  [ "${status[$k]}" = FAIL ] && exit 1
done
exit 0
