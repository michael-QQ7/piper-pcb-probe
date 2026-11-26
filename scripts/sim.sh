#!/usr/bin/env bash
# [宿主機或容器] 啟動官方 PiPER X 單臂 MoveIt 2 虛擬演示（mock_components/GenericSystem，不連真機）。
#   ./scripts/sim.sh                 前景執行，RViz 顯示在 noVNC 桌面
#   ./scripts/sim.sh --detach        背景執行，日誌 /ws/log/sim/sim.log
#   ./scripts/sim.sh --headless      不開 RViz（CI / 自動測試）
#   ./scripts/sim.sh --stop          停止背景演示
#   ./scripts/sim.sh --status        顯示狀態
#   ./scripts/sim.sh --probe         改啟動 PCB 探針工作站（pcb_probe/probe_sim.launch.py：TCP 在針尖 + 測點標記）
# 環境變數：ARM_TYPE（預設 piper_x）、EFFECTOR_TYPE（預設 none）；--probe 時用 PROBE_ROBOT（預設 piper_x）、
#           PROBE_TOOL（預設取機型設定的 default_tool）
source "$(dirname "$0")/_common.sh"
forward_to_container "$0" "$@"
source_ros

ARM_TYPE="${ARM_TYPE:-piper_x}"
EFFECTOR_TYPE="${EFFECTOR_TYPE:-none}"
LOG_DIR=/ws/log/sim
PID_FILE="$LOG_DIR/sim.pid"
MODE_FILE="$LOG_DIR/sim.mode"
mkdir -p "$LOG_DIR"

detach=0; use_rviz=true; action=run; probe=0
for a in "$@"; do
  case "$a" in
    --detach) detach=1 ;;
    --probe) probe=1 ;;
    --headless) use_rviz=false ;;
    --stop) action=stop ;;
    --status) action=status ;;
    *) err "未知參數 $a"; exit 2 ;;
  esac
done

is_running() { [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; }

case "$action" in
  stop)
    if is_running; then
      pid="$(cat "$PID_FILE")"
      log "停止演示 (pgid $pid)"
      kill -INT -- "-$pid" 2>/dev/null || true
      for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
      kill -KILL -- "-$pid" 2>/dev/null || true
    else
      log "沒有背景演示在執行"
    fi
    rm -f "$PID_FILE" "$MODE_FILE"
    exit 0 ;;
  status)
    if is_running; then log "背景演示執行中 (pid $(cat "$PID_FILE")，模式 $(cat "$MODE_FILE" 2>/dev/null || echo default))"
    else log "背景演示未執行"; fi
    pgrep -af "moveit_ros_move_group/move_group|ros2_control_node|rviz2" | sed 's/^/  /' || true
    exit 0 ;;
esac

if is_running || pgrep -f "moveit_ros_move_group/move_group" >/dev/null; then
  err "已有演示在執行（./scripts/sim.sh --status 查看），先 ./scripts/sim.sh --stop 或關閉前景演示"; exit 1
fi
if [ ! -f /ws/install/setup.bash ]; then err "尚未編譯，先執行 ./scripts/build.sh"; exit 1; fi

if [ "$probe" -eq 1 ]; then
  mode="probe:${PROBE_ROBOT:-piper_x}:${PROBE_TOOL:-default}"
  cmd=(ros2 launch pcb_probe probe_sim.launch.py "robot:=${PROBE_ROBOT:-piper_x}" "use_rviz:=${use_rviz}")
  # 空值的 launch 參數（tool:=）會被 ros2 launch 拒絕，只在有指定時才傳
  if [ -n "${PROBE_TOOL:-}" ]; then cmd+=("tool:=${PROBE_TOOL}"); fi
else
  mode="default:${ARM_TYPE}"
  cmd=(ros2 launch agx_arm_moveit demo.launch.py
       "arm_type:=${ARM_TYPE}" "effector_type:=${EFFECTOR_TYPE}" "use_rviz:=${use_rviz}")
fi
log "${cmd[*]}"
if [ "$use_rviz" = true ]; then
  log "RViz 將顯示於 http://localhost:6080/vnc.html?autoconnect=1&resize=remote"
fi
if [ "$detach" -eq 1 ]; then
  setsid nohup "${cmd[@]}" > "$LOG_DIR/sim.log" 2>&1 < /dev/null &
  echo $! > "$PID_FILE"
  echo "$mode" > "$MODE_FILE"
  log "背景執行 pid $(cat "$PID_FILE")，日誌 $LOG_DIR/sim.log"
else
  exec "${cmd[@]}"
fi
