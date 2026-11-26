#!/usr/bin/env bash
# [宿主機或容器] 第三階段：KiCad 多焊盤探測序列演示（虛擬 mock，不連真機）。
#   ./scripts/sequence_demo.sh                          dry-run（預設）：KiCad 焊盤 → 標定 → 逐點規劃與驗證，不動手臂
#   ./scripts/sequence_demo.sh --mode sim               模擬執行：安全高度 → 沿法線低速接近 → 接觸 → 模擬量測 → 回撤
#   ./scripts/sequence_demo.sh --sequence kicad_bottom  反面（翻面放置）場景
#   ./scripts/sequence_demo.sh --points TP1.1 R2.1      只處理指定焊盤
#   ./scripts/sequence_demo.sh --max-points 5           只處理排序後前 5 個
#   ./scripts/sequence_demo.sh --headless               不開 RViz
#   ./scripts/sequence_demo.sh --stop                   停止演示
# 若探針工作站未執行，依序列設定的工具（config/sequence/<name>.yaml 的 tool）啟動 ./scripts/sim.sh --probe --detach。
# --mode hardware 本階段一律被安全聯鎖拒絕（exit 4）。
# 報告：log/probe/seq_<時間>_<序列>_<模式>.json（同名 .csv 量測表、.svg 板子與探測順序）
# 環境變數：PROBE_ROBOT（預設 piper_x）
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
source_ros

sequence=kicad_demo; mode=""; pts=(); rest=(); sim_flags=(--probe --detach)
while [ "$#" -gt 0 ]; do
  case "$1" in
    --sequence) sequence="$2"; shift ;;
    --mode) mode="$2"; shift ;;
    --points) shift; while [ "$#" -gt 0 ] && [[ "$1" != --* ]]; do pts+=("$1"); shift; done; continue ;;
    --max-points) rest+=(--max-points "$2"); shift ;;
    --headless) sim_flags+=(--headless) ;;
    --stop) exec /ws/scripts/sim.sh --stop ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) err "未知參數 $1"; exit 2 ;;
  esac
  shift
done
if [ ${#pts[@]} -gt 0 ]; then rest+=(--points "${pts[@]}"); fi

robot="${PROBE_ROBOT:-piper_x}"
tool="$(python3 -c "from pcb_probe.config import load_sequence; print(load_sequence('${sequence}').get('tool') or '')")" || exit 1
want="probe:${robot}:${tool:-default}"
if pgrep -f "moveit_ros_move_group/move_group" >/dev/null; then
  have="$(cat /ws/log/sim/sim.mode 2>/dev/null || echo unknown)"
  if [ "$have" != "$want" ]; then
    err "目前執行的工作站是 ${have}，序列 ${sequence} 需要 ${want}（TCP 必須在 ${tool} 的針尖）。先 ./scripts/sim.sh --stop"
    exit 1
  fi
  log "探針工作站已在執行（${have}）"
else
  log "啟動探針工作站（robot=${robot}，tool=${tool}）"
  : > /ws/log/sim/sim.log 2>/dev/null || true
  PROBE_ROBOT="$robot" PROBE_TOOL="$tool" /ws/scripts/sim.sh "${sim_flags[@]}"
  wait_sim_ready 90 || exit 1
  if [[ " ${sim_flags[*]} " != *" --headless "* ]]; then sleep 6; fi
fi
if [[ " ${sim_flags[*]} " != *" --headless "* ]]; then
  log "RViz：http://localhost:6080/vnc.html?autoconnect=1&resize=remote"
fi

mkdir -p /ws/log/probe
report="/ws/log/probe/seq_$(date +%Y%m%d-%H%M%S)_${sequence}_${mode:-default}.json"
rc=0
mode_args=()
if [ -n "$mode" ]; then mode_args=(--mode "$mode"); fi
ros2 run pcb_probe probe_sequence --sequence "$sequence" --robot "$robot" --report "$report" \
  ${mode_args[@]+"${mode_args[@]}"} ${rest[@]+"${rest[@]}"} || rc=$?
log "報告：${report#/ws/}（同名 .csv / .svg；exit ${rc}：0 完成 / 1 系統錯誤 / 2 拒絕中止 / 3 執行失敗 / 4 安全聯鎖拒絕）"
log "停止演示：./scripts/sequence_demo.sh --stop"
exit "$rc"
