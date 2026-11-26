#!/usr/bin/env bash
# [宿主機或容器] PCB 單測點探針演示（虛擬 mock，不連真機）。
#   ./scripts/probe_demo.sh                        TP1：上方 → 沿法線直線接近 → 停在間隙 → 原路回撤 → 回起點
#   ./scripts/probe_demo.sh --point TP3            指定測點（TP1–TP4，見 src/pcb_probe/config/scenes/pcb_demo.yaml）
#   ./scripts/probe_demo.sh --variant blocked      障礙物擋住接近路徑 → 拒絕執行（exit 2）
#   ./scripts/probe_demo.sh --variant far_board    PCB 在工作範圍外 → 不可達，拒絕執行（exit 2）
#   ./scripts/probe_demo.sh --plan-only            只規劃與驗證，不動手臂
#   ./scripts/probe_demo.sh --dwell 3              針尖停在測點上方 3 秒（方便在 RViz 觀察）
#   ./scripts/probe_demo.sh --headless             不開 RViz
#   ./scripts/probe_demo.sh --stop                 停止演示
# 若探針工作站尚未執行，會先以背景方式啟動（./scripts/sim.sh --probe --detach），完成後保持執行以便在 RViz 查看。
# 報告：log/probe/demo_<時間>_<測點>_<變體>.json
# 環境變數：PROBE_ROBOT（預設 piper_x）
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
source_ros

point=TP1; variant=nominal; extra=(); sim_flags=(--probe --detach)
while [ "$#" -gt 0 ]; do
  case "$1" in
    --point) point="$2"; shift ;;
    --variant) variant="$2"; shift ;;
    --plan-only) extra+=(--plan-only) ;;
    --dwell) extra+=(--dwell "$2"); shift ;;
    --headless) sim_flags+=(--headless) ;;
    --stop) exec /ws/scripts/sim.sh --stop ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) err "未知參數 $1"; exit 2 ;;
  esac
  shift
done

robot="${PROBE_ROBOT:-piper_x}"
if pgrep -f "moveit_ros_move_group/move_group" >/dev/null; then
  if ! pgrep -f "probe_sim.launch.py" >/dev/null; then
    err "目前執行的是一般演示（TCP 不在探針針尖）。先 ./scripts/sim.sh --stop 再執行本腳本"; exit 1
  fi
  log "探針工作站已在執行"
else
  log "啟動探針工作站（robot=${robot}）"
  : > /ws/log/sim/sim.log 2>/dev/null || true
  PROBE_ROBOT="$robot" /ws/scripts/sim.sh "${sim_flags[@]}"
  wait_sim_ready 90 || exit 1
  # RViz 載入機器人模型需要幾秒，等它就緒再開始動作，畫面才看得到完整過程
  if [[ " ${sim_flags[*]} " != *" --headless "* ]]; then sleep 6; fi
fi
if [[ " ${sim_flags[*]} " != *" --headless "* ]]; then
  log "RViz：http://localhost:6080/vnc.html?autoconnect=1&resize=remote"
fi

mkdir -p /ws/log/probe
report="/ws/log/probe/demo_$(date +%Y%m%d-%H%M%S)_${point}_${variant}.json"
rc=0
ros2 run pcb_probe probe_task --robot "$robot" --point "$point" --variant "$variant" \
  --report "$report" ${extra[@]+"${extra[@]}"} || rc=$?
log "報告：${report#/ws/}（exit ${rc}：0 完成 / 2 拒絕執行 / 3 執行失敗 / 1 系統錯誤）"
log "停止演示：./scripts/probe_demo.sh --stop"
exit "$rc"
