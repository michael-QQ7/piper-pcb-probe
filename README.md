# PiPER X PCB 自動化電氣檢測系統（piper_ws）

基於兩台 AgileX PiPER X 六軸機械臂的 PCB 自動化電氣檢測系統開發工作空間。
目前處於 **第三階段：KiCad 焊盤 → 自動探針定位與多焊盤探測序列（虛擬 / dry-run）**，只做虛擬機械臂驗證，
不連接真機、不做硬體使能；量測為 Mock。第一、二階段（單臂虛擬環境、單測點探針）與 **末端執行器機械設計 v0.1**（`mechanical/`）已完成。
進度見 [docs/PROGRESS.md](docs/PROGRESS.md)。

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

## 第二階段：PCB 單測點探針（虛擬）

在 RViz 裡看到機械臂帶著探針，從測點上方沿板面法線直線接近、停在 2 mm 間隙、沿原路徑回撤：

```bash
./scripts/probe_demo.sh                    # 演示（TP1）；--point TP3、--variant blocked|far_board、--dwell 3、--stop
./scripts/probe_test.sh                    # 驗收：單元測試 + 探針任務 P1–P7 + 第一階段 T1–T9
```

設計、座標系、拒絕條件與**需實物標定的參數**見 [docs/PCB_PROBE.md](docs/PCB_PROBE.md)；
候選機型（PiPER 系列、AIRBOT Play）核對見 [docs/ROBOT_MODELS.md](docs/ROBOT_MODELS.md)。

![TP1](docs/images/rviz_probe_tp1_stop.png)

## 第三階段：KiCad 多焊盤探測序列（虛擬 / dry-run）

從 KiCad 板檔讀出焊盤（元件、焊盤、網路、正反面），經 PCB↔基座標定轉到機械臂座標，逐點「安全高度 → 沿法線低速接近 →
接觸（彈簧針壓縮）→ 模擬量測 → 抬升 → 下一點」。預設 dry-run（只規劃不動手臂）；`--mode sim` 先確認 ros2_control 全是
mock 硬體才送軌跡；真機模式本階段一律拒絕。

```bash
./scripts/sequence_demo.sh                    # dry-run：17 個焊盤逐點規劃與驗證（C1 焊盤在元件本體下 → 拒絕）
./scripts/sequence_demo.sh --mode sim         # 模擬執行 + Mock 量測（RViz 看到逐點接近 / 回撤、焊盤狀態著色）
./scripts/sequence_demo.sh --sequence kicad_bottom   # 板子翻面、探測反面焊盤
./scripts/probe_test.sh                       # 驗收：unit + P1–P7 + S1–S8 + T1–T9
```

不需要 ROS 的工具：`python3 -m pcb_probe.kicad_cli`（焊盤 JSON / CSV / SVG）、`pcb_probe.calibration_cli`（基準點標定）、
`pcb_probe.reach_cli`（離線可達性）。探針尺寸目前是**工程假設**（100 mm、Ø10、法蘭→針尖 120 mm），集中在
`src/pcb_probe/config/tools/probe_v1_assumed.yaml`。設計、座標鏈、安全聯鎖、需實物確認的參數見 [docs/KICAD_SEQUENCE.md](docs/KICAD_SEQUENCE.md)。

![KiCad pads](docs/images/kicad_demo_pads.png)

## 末端執行器機械設計（CAD）

PiPER X 末端探針執行器 v0.1 的參數化 CAD（CadQuery），匯出 STEP 給 SolidWorks。兩版：經官方法蘭（建議）/ 直鎖 J6 輸出端。
官方未公開 STEP，介面依 PiPER X 官方手冊圖面重建並與官方 URDF 網格交叉核對；每個尺寸都標了來源與「待確認」狀態。

```bash
mechanical/.venv/bin/python mechanical/build.py      # → mechanical/export/（組合件 *_asm.step、單件 STEP、STL、BOM）
mechanical/.venv/bin/python mechanical/validate.py   # 幾何驗證（介面 vs 手冊/網格、干涉、孔位、TCP、全行程間隙）
```

安裝與 Windows 指令見 [mechanical/README.md](mechanical/README.md)；設計、驗證結果與待確認清單見 [docs/END_EFFECTOR.md](docs/END_EFFECTOR.md)。

![flange](mechanical/export/flange/preview_flange.png)

## 腳本一覽

| 腳本 | 執行位置 | 作用 |
|---|---|---|
| `scripts/up.sh [--build]` | Mac | 啟動（必要時建置）容器，等待 noVNC 就緒並印出網址 |
| `scripts/shell.sh` | Mac | 進入容器互動 shell（已 source ROS 與工作空間） |
| `scripts/setup_sources.sh` | Mac / 容器 | `vcs import` 官方原始碼（含 submodule） |
| `scripts/build.sh [colcon 參數]` | Mac / 容器 | `rosdep check` + `colcon build --symlink-install` |
| `scripts/sim.sh [--detach] [--headless] [--stop] [--status] [--probe]` | Mac / 容器 | 官方 `agx_arm_moveit demo.launch.py`，預設 `arm_type:=piper_x`；`--probe` 改啟動探針工作站（TCP 在針尖） |
| `scripts/test.sh [--colcon]` | Mac / 容器 | 單臂虛擬驗證（T1–T9），報告寫入 `log/test/` |
| `scripts/probe_demo.sh [--point TPn] [--variant v] [--plan-only] [--dwell s] [--headless] [--stop]` | Mac / 容器 | 單測點探針演示，報告寫入 `log/probe/` |
| `scripts/probe_test.sh [--rviz] [--skip-seq] [--skip-base]` | Mac / 容器 | 探針驗收 unit + P1–P7 + S1–S8 + T1–T9（需無演示執行），報告寫入 `log/test/` |
| `scripts/sequence_demo.sh [--sequence s] [--mode dry_run\|sim] [--points …] [--max-points N] [--headless] [--stop]` | Mac / 容器 | 第三階段 KiCad 多焊盤序列演示，報告 `log/probe/seq_*.json/.csv/.svg` |
| `scripts/cloud_docker.sh up\|build\|test\|exec\|stop` | 雲端 | Claude Code Cloud：Docker Hub MoveIt 2 映像 + 無網路容器跑 ROS 驗收 |

環境變數：`ARM_TYPE`（預設 `piper_x`）、`EFFECTOR_TYPE`（預設 `none`，可用 `agx_gripper`）；
探針腳本用 `PROBE_ROBOT`（`piper_x` 預設，另有 `piper`、`piper_l`、`piper_h` 已實測，`airbot_play` 未實測）、`PROBE_TOOL`。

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
src/pcb_probe/        自建：PCB 探針任務（任務邏輯、KiCad、標定、序列、量測；config/robots|tools|scenes|task|boards|calib|measurement|sequence；urdf/）
scripts/              標準化啟動 / 編譯 / 測試 / 演示腳本
tests/sim/            虛擬驗證程式（verify_single_arm.py：T1–T9；verify_probe_task.py：P1–P7；verify_sequence.py：S1–S8）
tools/kicad/          演示板產生器（KiCad pcbnew，非執行期依賴）
mechanical/           末端執行器參數化 CAD（params/、piper_ee/、build.py、validate.py、export/、vendor/agilex/SOURCES.md）
third_party/          外部參考原始碼（AIRBOT，只讀檢查，git 忽略）
docs/                 ARCHITECTURE.md、PROGRESS.md、PCB_PROBE.md、KICAD_SEQUENCE.md、ROBOT_MODELS.md、END_EFFECTOR.md、CLOUD_SYNC.md
```

## GitHub 同步與 Claude Code Cloud

倉庫只含自主開發內容；官方碼由 `piper.repos` / `third_party.repos` 恢復。雲端 session 啟動時自動執行
`scripts/cloud_setup.sh --lite`；雲端沒有 ROS apt 來源時，用 `scripts/cloud_docker.sh`（Docker Hub 的 MoveIt 2 映像、
`--network none` 容器）跑完整虛擬驗收（2026-11-26 實測）。上傳、雲端開發與同步回本地的流程見 `docs/CLOUD_SYNC.md`。

## 安全規範

* 目前 **禁止** 啟動 `agx_arm_ctrl` 連接真機（`start_single_agx_arm*.launch.py`）、啟用 CAN 或硬體使能。
* `probe_sequence` 預設 dry-run；sim 模式只在 ros2_control 全為 `mock_components/GenericSystem` 時送軌跡；hardware 模式一律拒絕。
* noVNC 只綁定 `127.0.0.1:6080`，VNC 無密碼，不要改成 `0.0.0.0`。
* 不推送到遠端倉庫，除非取得授權。

更多細節見 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 與 [docs/PROGRESS.md](docs/PROGRESS.md)。
