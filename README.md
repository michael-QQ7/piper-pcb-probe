# PiPER X PCB 自動化電氣檢測系統（piper_ws）

基於兩台 AgileX PiPER X 六軸機械臂的 PCB 自動化電氣檢測系統開發工作空間。
目前處於 **第一階段：單臂虛擬環境**，只做虛擬機械臂驗證，不連接真機、不做硬體使能。

* 開發主機：Apple M2 Mac（arm64）+ Docker Desktop
* 容器：Ubuntu 22.04 + ROS 2 Humble（`linux/arm64`），Compose 專案 `piper_ws`，服務 `ros`
* 官方軟體：[agx_arm_ros](https://github.com/agilexrobotics/agx_arm_ros)（ROS 2 驅動 + MoveIt 2 設定）、
  [agx_arm_urdf](https://github.com/agilexrobotics/agx_arm_urdf)（子模組）、
  [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm)（Python SDK）
* 最終部署：地瓜機器人 RDK（同為 arm64 / Ubuntu 22.04 / Humble）

## 快速開始（在 Mac 終端機執行）

```bash
cd /Users/q/piper_ws
./scripts/up.sh                 # 建置鏡像（首次）並啟動容器與 noVNC
./scripts/setup_sources.sh      # 依 piper.repos 取得官方原始碼（已存在則跳過）
./scripts/build.sh              # rosdep 檢查 + colcon build
./scripts/sim.sh                # 啟動 PiPER X 單臂 MoveIt 2 虛擬演示（含 RViz）
```

瀏覽器開啟 RViz 桌面：<http://localhost:6080/vnc.html?autoconnect=1&resize=remote>

另開一個終端機執行自動驗證（演示已開時會直接驗證，RViz 中可看到手臂移動）：

```bash
./scripts/test.sh
```

第一階段實測：`./scripts/test.sh` 9/9 通過（關節運動、FK/IK、OMPL 規劃、軌跡執行、Plan & Execute、直線路徑），
細節見 [docs/PROGRESS.md](docs/PROGRESS.md)。首次建置鏡像約需 20 分鐘。

所有 `scripts/*.sh`（`up.sh`、`shell.sh` 除外）在 Mac 上執行時會自動轉到容器內執行，也可以在容器內直接執行。

## 腳本一覽

| 腳本 | 執行位置 | 作用 |
|---|---|---|
| `scripts/up.sh [--build]` | Mac | 啟動（必要時建置）容器，等待 noVNC 就緒並印出網址 |
| `scripts/shell.sh` | Mac | 進入容器互動 shell（已 source ROS 與工作空間） |
| `scripts/setup_sources.sh` | Mac / 容器 | `vcs import` 官方原始碼（含 submodule） |
| `scripts/build.sh [colcon 參數]` | Mac / 容器 | `rosdep check` + `colcon build --symlink-install` |
| `scripts/sim.sh [--detach] [--headless] [--stop] [--status]` | Mac / 容器 | 官方 `agx_arm_moveit demo.launch.py`，預設 `arm_type:=piper_x` |
| `scripts/test.sh [--colcon]` | Mac / 容器 | 單臂虛擬驗證（T1–T9），報告寫入 `log/test/` |

環境變數：`ARM_TYPE`（預設 `piper_x`）、`EFFECTOR_TYPE`（預設 `none`，可用 `agx_gripper`）。

## RViz 操作

1. 打開 noVNC 網址，桌面上會看到 RViz（若關掉了：在桌面按右鍵 → RViz2，或重新執行 `./scripts/sim.sh`）。
2. 拖動末端的互動標記（6D 球）設定目標位姿。
3. 左側 **MotionPlanning → Planning**：`Planning Group` 選 `arm`，`Goal State` 可選 `home`，按 **Plan & Execute**。

## 目錄結構

```
compose.yaml          Docker Compose
docker/               Dockerfile、supervisord.conf、fluxbox、requirements.txt
piper.repos           官方原始碼版本鎖定
src/agx_arm_ros/      官方 ROS 2 驅動（vcstool 管理，不納入本倉庫 git）
scripts/              標準化啟動 / 編譯 / 測試腳本
tests/sim/            虛擬驗證程式
docs/                 ARCHITECTURE.md、PROGRESS.md
```

## 安全規範

* 本階段 **禁止** 啟動 `agx_arm_ctrl` 連接真機（`start_single_agx_arm*.launch.py`）、啟用 CAN 或硬體使能。
* noVNC 只綁定 `127.0.0.1:6080`，VNC 無密碼，不要改成 `0.0.0.0`。
* 不推送到遠端倉庫，除非取得授權。

更多細節見 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 與 [docs/PROGRESS.md](docs/PROGRESS.md)。
