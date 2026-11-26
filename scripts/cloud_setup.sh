#!/usr/bin/env bash
# [Claude Code Cloud / 任意無 Docker 的 Linux] 從 GitHub 私有倉庫簽出後恢復開發環境。冪等，可重複執行。
#
#   bash scripts/cloud_setup.sh            = --lite
#   bash scripts/cloud_setup.sh --lite     官方原始碼（piper.repos，含 submodule）+ Python venv（numpy/pyyaml/pytest/vcstool）
#                                          + pcb_probe 純幾何單元測試。KiCad 解析、座標轉換等純 Python 開發只需要這一步。
#   bash scripts/cloud_setup.sh --ros      另外安裝 ROS 2 Humble + MoveIt 2 並 colcon build：
#                                            Ubuntu 22.04 → apt（packages.ros.org，套件清單取自 docker/Dockerfile）
#                                            其他發行版   → RoboStack（micromamba + conda-forge，環境 ros_humble）【未實測】
#   bash scripts/cloud_setup.sh --mech     mechanical/.venv（CadQuery）+ build.py + validate.py
#   bash scripts/cloud_setup.sh --third-party   依 third_party.repos 取回 AIRBOT 參考碼（只閱讀，不編譯）
#   bash scripts/cloud_setup.sh --all      以上全部
#   （ROS 2 另一條路：bash scripts/cloud_docker.sh —— Docker Hub 的 MoveIt 2 映像 + 無網路容器，2026-11-26 雲端實測可用）
#
# 安全：只做虛擬環境；不啟動真機 launch、不設定 CAN、不安裝 pyAgxArm（真機 SDK，雲端用不到）。
# 結果摘要寫到 log/cloud_setup.txt。
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
mkdir -p log
SUMMARY="$REPO/log/cloud_setup.txt"
: > "$SUMMARY"

log()  { echo -e "\033[1;34m[cloud]\033[0m $*"; }
err()  { echo -e "\033[1;31m[cloud]\033[0m $*" >&2; }
note() { echo "$*" | tee -a "$SUMMARY"; }

do_lite=0; do_ros=0; do_mech=0; do_tp=0
[ "$#" -eq 0 ] && do_lite=1
for a in "$@"; do
  case "$a" in
    --lite) do_lite=1 ;;
    --ros) do_lite=1; do_ros=1 ;;
    --mech) do_mech=1 ;;
    --third-party) do_lite=1; do_tp=1 ;;
    --all) do_lite=1; do_ros=1; do_mech=1; do_tp=1 ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) err "未知參數 $a"; exit 2 ;;
  esac
done

SUDO=""
if [ "$(id -u)" -ne 0 ]; then command -v sudo >/dev/null && SUDO="sudo -n"; fi
. /etc/os-release 2>/dev/null || true
note "系統：${PRETTY_NAME:-unknown} / $(uname -m) / python3 $(python3 -V 2>&1 | cut -d' ' -f2)"

# ---------------------------------------------------------------------------
# /ws：既有腳本與 launch 以容器路徑 /ws 為專案根目錄；雲端沒有容器，用符號連結對齊。
# ---------------------------------------------------------------------------
if [ ! -e /ws ]; then
  if $SUDO ln -s "$REPO" /ws 2>/dev/null; then note "/ws -> $REPO"; else note "無法建立 /ws（無 root），依賴 /ws 的腳本需手動調整"; fi
fi

# ---------------------------------------------------------------------------
# 1. lite：Python venv + 官方原始碼 + 單元測試
# ---------------------------------------------------------------------------
VENV="$REPO/.venv"
if [ "$do_lite" = 1 ]; then
  if [ ! -x "$VENV/bin/python" ]; then
    log "建立 $VENV"
    if ! python3 -m venv "$VENV" 2>/dev/null; then
      $SUDO apt-get install -y -qq python3-venv >/dev/null 2>&1 && python3 -m venv "$VENV"
    fi
  fi
  if [ -x "$VENV/bin/python" ]; then
    # --system-site-packages 不用：ROS 的 python 另由 apt / RoboStack 提供，venv 只給純 Python 開發與測試
    "$VENV/bin/pip" install -q --upgrade pip >/dev/null
    # vcstool 匯入 pkg_resources；setuptools ≥ 81 已移除它（2026-11 雲端實測 vcs 因此失敗），鎖 < 81
    "$VENV/bin/pip" install -q numpy pyyaml pytest vcstool "setuptools<81" \
      && note "venv：OK（$VENV；numpy / pyyaml / pytest / vcstool）" || note "venv：pip 安裝失敗"
  else
    note "venv：建立失敗（缺 python3-venv）"
  fi

  log "依 piper.repos 取回官方原始碼（已存在則跳過）"
  if [ -d src/agx_arm_ros/.git ]; then
    note "官方原始碼：已存在 src/agx_arm_ros"
  elif "$VENV/bin/vcs" import --recursive --skip-existing --input piper.repos src; then
    note "官方原始碼：OK"
  else
    note "官方原始碼：失敗（檢查 github.com 連線）"
  fi
  if [ -d src/agx_arm_ros/.git ]; then
    pinned="$(awk '/version:/{print $2; exit}' piper.repos)"
    actual="$(git -C src/agx_arm_ros rev-parse HEAD)"
    [ "$pinned" = "$actual" ] && note "agx_arm_ros @ $actual（與 piper.repos 一致）" \
                              || note "警告：agx_arm_ros @ $actual，piper.repos 釘選 $pinned"
    git -C src/agx_arm_ros submodule status --recursive | sed 's/^/  submodule /' | tee -a "$SUMMARY"
  fi

  log "pcb_probe 單元測試（純幾何 / 設定檔，不需要 ROS）"
  if "$VENV/bin/python" -m pytest -q src/pcb_probe/test --junitxml=log/cloud_unit.xml >log/cloud_unit.txt 2>&1; then
    note "pcb_probe 單元測試：PASS（$(tail -1 log/cloud_unit.txt)）"
  else
    note "pcb_probe 單元測試：FAIL（見 log/cloud_unit.txt）"
  fi
fi

if [ "$do_tp" = 1 ]; then
  mkdir -p third_party
  "$VENV/bin/vcs" import --skip-existing --input third_party.repos third_party \
    && note "third_party：OK（只閱讀，勿編譯）" || note "third_party：失敗"
fi

# ---------------------------------------------------------------------------
# 2. ROS 2 Humble
# ---------------------------------------------------------------------------
ros_pkgs() { grep -oE 'ros-humble-[a-z0-9-]+' docker/Dockerfile | grep -vE 'rviz|joint-state-publisher-gui' | sort -u; }

install_ros_apt() {
  log "Ubuntu 22.04：以 apt 安裝 ROS 2 Humble"
  $SUDO apt-get update -qq && $SUDO apt-get install -y -qq curl gnupg lsb-release locales >/dev/null || return 1
  $SUDO locale-gen en_US.UTF-8 >/dev/null 2>&1 || true
  if [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
    $SUDO curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg || return 1
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
      | $SUDO tee /etc/apt/sources.list.d/ros2.list >/dev/null
  fi
  $SUDO apt-get update -qq || return 1
  # shellcheck disable=SC2046
  $SUDO apt-get install -y -qq --no-install-recommends ros-humble-ros-base python3-colcon-common-extensions \
    python3-rosdep python3-pytest python3-numpy python3-yaml $(ros_pkgs) || return 1
  ROS_SETUP=/opt/ros/humble/setup.bash
}

install_ros_robostack() {
  log "非 Ubuntu 22.04：以 RoboStack（conda-forge）安裝 ROS 2 Humble【未實測】"
  local mm="$HOME/.local/bin/micromamba" arch
  case "$(uname -m)" in x86_64) arch=linux-64 ;; aarch64) arch=linux-aarch64 ;; *) return 1 ;; esac
  if [ ! -x "$mm" ]; then
    mkdir -p "$(dirname "$mm")"
    curl -fsSL "https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-${arch}" -o "$mm" && chmod +x "$mm" || return 1
  fi
  export MAMBA_ROOT_PREFIX="$HOME/micromamba"
  local env="$MAMBA_ROOT_PREFIX/envs/ros_humble"
  if [ ! -d "$env" ]; then
    local chans=(-c robostack-staging -c conda-forge)
    local base=(ros-humble-ros-base colcon-common-extensions pytest numpy pyyaml compilers cmake pkg-config make ninja)
    # 先試 Dockerfile 的完整清單；解不出來就退到核心清單
    # shellcheck disable=SC2046
    "$mm" create -y -q -n ros_humble "${chans[@]}" "${base[@]}" $(ros_pkgs) \
      || "$mm" create -y -q -n ros_humble "${chans[@]}" "${base[@]}" ros-humble-moveit ros-humble-ros2-control \
           ros-humble-ros2-controllers ros-humble-xacro ros-humble-robot-state-publisher \
      || return 1
  fi
  # 既有腳本 source /opt/ros/humble/setup.bash；在不存在時放一個轉接檔
  ROS_SETUP="$REPO/log/robostack_setup.bash"
  cat > "$ROS_SETUP" <<EOF
export MAMBA_ROOT_PREFIX="$MAMBA_ROOT_PREFIX"
eval "\$("$mm" shell hook -s bash)"
micromamba activate ros_humble
EOF
  if [ ! -e /opt/ros/humble/setup.bash ] && $SUDO mkdir -p /opt/ros/humble 2>/dev/null; then
    $SUDO ln -sf "$ROS_SETUP" /opt/ros/humble/setup.bash
  fi
}

if [ "$do_ros" = 1 ]; then
  ROS_SETUP=""
  if [ -f /opt/ros/humble/setup.bash ]; then
    ROS_SETUP=/opt/ros/humble/setup.bash; note "ROS 2 Humble：已存在"
  elif [ "${VERSION_CODENAME:-}" = jammy ]; then
    install_ros_apt && note "ROS 2 Humble：apt 安裝 OK" || note "ROS 2 Humble：apt 安裝失敗（packages.ros.org 可能未在網路白名單）"
  else
    install_ros_robostack && note "ROS 2 Humble：RoboStack 安裝 OK（未實測過 MoveIt 演示）" || note "ROS 2 Humble：RoboStack 安裝失敗"
  fi
  if [ -n "$ROS_SETUP" ] && [ -f "$ROS_SETUP" ]; then
    log "colcon build"
    if ( set +u; source "$ROS_SETUP"; export LC_NUMERIC=en_US.UTF-8
         colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers console_cohesion+ ) >log/cloud_colcon.txt 2>&1; then
      note "colcon build：OK（下一步：PIPER_IN_CONTAINER=1 ./scripts/probe_test.sh）"
    else
      note "colcon build：FAIL（見 log/cloud_colcon.txt 尾端）"
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 3. mechanical（CadQuery）
# ---------------------------------------------------------------------------
if [ "$do_mech" = 1 ]; then
  MV="$REPO/mechanical/.venv"
  [ -x "$MV/bin/python" ] || python3 -m venv "$MV"
  if "$MV/bin/pip" install -q -r mechanical/requirements.txt; then
    "$MV/bin/python" mechanical/build.py >log/cloud_mech_build.txt 2>&1 \
      && "$MV/bin/python" mechanical/validate.py >log/cloud_mech_validate.txt 2>&1 \
      && note "mechanical build + validate：PASS" || note "mechanical：FAIL（見 log/cloud_mech_*.txt）"
    # build.py 會重新匯出 STEP / STL；雲端與 Windows 的 OCC 輸出可能有時間戳差異，提交前請 git diff 確認
  else
    note "mechanical：pip 安裝失敗（cadquery-ocp 需有對應 Python 版本的 wheel；requirements 在 Python 3.11 實測）"
  fi
fi

echo; log "摘要（log/cloud_setup.txt）："; cat "$SUMMARY"
cat <<'EOF'

雲端提示：
  * 雲端沒有 Docker：既有 scripts/*.sh 執行前先 export PIPER_IN_CONTAINER=1（略過轉送到容器）。
  * 不要執行 can_activate.sh 或真機 launch（AGENTS.md 硬性規則 1）。
  * 純 Python 測試：.venv/bin/python -m pytest -q src/pcb_probe/test
  * ROS 2 / MoveIt 2 虛擬驗收（雲端無 ROS apt 來源時）：bash scripts/cloud_docker.sh up && bash scripts/cloud_docker.sh test
EOF
