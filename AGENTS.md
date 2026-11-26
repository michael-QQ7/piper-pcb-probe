# AGENTS.md — 給 AI 代理（Codex、Claude Code 等）與人工開發者的接手指南

本檔是工作規則的唯一來源；`CLAUDE.md` 透過 `@AGENTS.md` 引用本檔。

## 專案

雙 AgileX PiPER X 六軸機械臂的 PCB 自動化電氣檢測系統。目前階段與進度見 `docs/PROGRESS.md`，架構見 `docs/ARCHITECTURE.md`。

## 硬性規則

1. **只允許虛擬機械臂測試。** 不啟動 `agx_arm_ctrl` 的真機 launch（`start_single_agx_arm*.launch.py`、`agx_arm_ctrl_single`），
   不執行 `can_activate.sh`、不設定 CAN 介面、不做硬體使能／運動。需要時先取得使用者批准。
   AIRBOT 的 `airbot_play` 節點（`play.launch.py`、`movit_to_airbot.launch.py`、`bringup.launch.py`）同樣是真機，不要啟動。
2. 不刪除既有容器、鏡像、Volume 或原始碼；不修改 macOS 全域設定；不降低系統安全性
   （例如不要把 noVNC 埠改綁 `0.0.0.0`）。
3. 可以用 Git 在本機管理版本，**未經授權不得推送到任何遠端**。
4. 不假設未經驗證的 SDK API、Topic、Action、關節參數；以官方原始碼與實測為準。
5. 不把未執行的測試寫成成功，不把虛擬驗證等同真機驗證。
6. 不同討論串／代理不要同時修改同一份核心設定（`compose.yaml`、`docker/Dockerfile`、`piper.repos`）。
7. 每完成一個階段，更新 `CLAUDE.md`／`AGENTS.md`、`README.md`、`docs/ARCHITECTURE.md`、`docs/PROGRESS.md`。
9. **外部下載的原始碼**（例如 `third_party/` 的 AIRBOT 倉庫）只可閱讀；在容器內編譯或執行前先取得使用者同意
   （第二階段時被本機權限設定擋下，見 `docs/ROBOT_MODELS.md`）。
10. 機型專屬名稱（規劃群組、末端 link、控制器、launch 參數）只能寫在 `src/pcb_probe/config/robots/*.yaml`，
    任務程式（`src/pcb_probe/pcb_probe/task.py`）不得出現機型名稱。
11. 機械設計（`mechanical/`）的官方介面尺寸必須標 `status`（`manual` 手冊標註 / `mesh` 官方網格量得 / `code` 官方原始碼 / `pending` 待確認）與來源；
    手冊與網格都沒有的值一律 `pending`，不可自行假設。官方 STEP 目前不存在（見 `mechanical/vendor/agilex/SOURCES.md`），
    下載的廠商檔案放 `mechanical/vendor/`（PDF 不進 git）並在 SOURCES.md 記錄網址與 SHA-256。
8. 文件與回報使用中文，保留必要英文術語。

## 環境

* 宿主機 Apple M2（arm64），專案根目錄 `/Users/q/piper_ws`，容器內掛載為 `/ws`。
* Compose 專案 `piper_ws`、服務 `ros`、鏡像 `piper_ws/ros:humble-dev`（`docker/Dockerfile`，FROM `ros:humble-ros-base-jammy`）。
* 所有 ROS 套件走 apt arm64 二進位；新依賴請加進 `docker/Dockerfile` 再重建，不要只在容器裡 `apt install`
  （容器重建後會遺失）。pip 依賴寫進 `docker/requirements.txt` 並鎖版本。
* 官方原始碼由 `piper.repos` 釘選，`src/agx_arm_ros/` 有自己的 git，**不要直接修改官方套件**；
  客製化放在 `src/` 下自己的套件或 launch 包裝。
* `warehouse_ros_mongo` 在 humble arm64 沒有套件，`build.sh` 的 rosdep 檢查已略過；不要用 `db:=true`。
* MoveIt 需要 `LC_NUMERIC=en_US.UTF-8`（鏡像與腳本已設定）。
* 鏡像建置預設走 apt 鏡像站（compose `ROS_APT_MIRROR` / `UBUNTU_APT_MIRROR`），因為本機到 packages.ros.org
  約 10 KB/s；首次完整建置約 20 分鐘，之後有 layer 快取。
* 判斷演示是否在跑請用行程（`pgrep -f moveit_ros_move_group/move_group` 或 `./scripts/sim.sh --status`），
  不要用 `ros2 node list`：ros2 daemon 的快取在節點結束後仍會短暫列出舊節點。
* 原容器備份鏡像 `piper_ws/ros:pre-phase1-backup` 不要刪除（使用者未授權）。

## Claude Code Cloud

雲端（`CLAUDE_CODE_REMOTE=true`）：SessionStart hook 自動跑 `scripts/cloud_setup.sh --lite`（官方碼、`.venv`、pcb_probe 單元測試）。
2026-11-26 實測：packages.ros.org 與 ROS apt 鏡像站被網路政策擋下（`--ros` 不可用），但 dockerd 已安裝、Docker Hub 可達 →
`scripts/cloud_docker.sh`（`moveit/moveit2:humble-release`、`--network none` 容器）可完整跑 `probe_test.sh`。
雲端結果屬虛擬驗證（amd64、MoveIt 2.5.9），完整驗收仍回 Mac 容器。Git 同步流程見 `docs/CLOUD_SYNC.md`；只能 push 到私有倉庫 `piper-pcb-probe`。

## 常用命令（Mac 終端機，於專案根目錄）

```bash
./scripts/up.sh            # 啟動容器 + noVNC（http://localhost:6080/vnc.html?autoconnect=1&resize=remote）
./scripts/build.sh         # rosdep check + colcon build --symlink-install
./scripts/sim.sh           # PiPER X 單臂 MoveIt 2 虛擬演示（RViz 顯示在 noVNC）
./scripts/sim.sh --detach --headless   # 背景、無 RViz
./scripts/sim.sh --probe --detach      # 探針工作站（TCP 在針尖，RViz 加測點標記）
./scripts/sim.sh --stop
./scripts/test.sh          # 虛擬驗證 T1–T9，報告 log/test/sim_verify_*.json
./scripts/probe_demo.sh    # 第二階段演示：TP1 接近 / 回撤（--point / --variant blocked|far_board / --dwell / --stop）
./scripts/probe_test.sh    # 探針驗收：pytest + P1–P7 + S1–S8 + T1–T9（需無演示執行；--skip-seq / --skip-base）
./scripts/sequence_demo.sh # 第三階段：KiCad 多焊盤序列（預設 dry-run；--mode sim / --sequence kicad_bottom / --points / --stop）
./scripts/shell.sh         # 進入容器
```

機械設計（宿主機專案內 venv，不需 Docker；Windows 已實測、macOS 未實測，詳見 `mechanical/README.md`）：

```bash
python3 -m venv mechanical/.venv && mechanical/.venv/bin/pip install -r mechanical/requirements.txt   # 一次
mechanical/.venv/bin/python mechanical/build.py      # 參數化 CAD → mechanical/export/（STEP / STL / BOM / 候選碰撞模型）
mechanical/.venv/bin/python mechanical/validate.py   # 幾何驗證，報告 log/mechanical/；FAIL → exit 1
```

（Windows 把 `.venv/bin/python` 換成 `.venv\Scripts\python.exe`。）

新增設定檔（`src/pcb_probe/config/**`、`urdf/`、`launch/`）後要重新 `./scripts/build.sh --packages-select pcb_probe`
（symlink-install 只為既有檔案建連結）；修改既有 `.py` / `.yaml` 不必重建。
`probe_task` / `probe_sequence` 的 exit code：0 完成、2 規劃階段拒絕、3 執行失敗、1 系統 / 設定錯誤、4 安全聯鎖拒絕（sequence）。

第三階段規則：
* `probe_sequence` 預設 `execution.mode: dry_run`；`sim` 只有在 `/controller_manager/list_hardware_components` 全為
  `mock_components/GenericSystem` 時才送軌跡；`hardware` 本階段一律拒絕（`safety.py`），不要為了測試而放寬。
* 探針尺寸、TCP、彈簧行程只寫在 `config/tools/*.yaml`（URDF/Xacro 由同一份 YAML 產生）；運動程式不得寫死尺寸。
* Mock 量測結果帶 `simulated: true`，報告與文件不得描述為硬體量測；標定檔若為合成資料必須保留 `synthetic: true`。
* `config/boards/pcb_demo.kicad_pcb` 與 `test/data/*_pcbnew_pads.json` 由 `tools/kicad/make_demo_board.py`（需 KiCad pcbnew）產生，不要手改。

在容器內也可直接執行同名腳本（`/ws/scripts/*.sh`）。直接用 docker 時：
`docker compose exec ros bash -lc '<命令>'`（login shell 會自動 source ROS 與 `/ws/install`）。

## 關鍵介面（已實測，虛擬模式）

| 介面 | 類型 | 說明 |
|---|---|---|
| `/control/joint_states` | topic `sensor_msgs/JointState` | ros2_control joint_state_broadcaster 輸出（demo 重映射），move_group 的狀態來源 |
| `/arm_controller/follow_joint_trajectory` | action `control_msgs/FollowJointTrajectory` | 關節軌跡執行 |
| `/move_action` | action `moveit_msgs/MoveGroup` | Plan & Execute |
| `/execute_trajectory` | action `moveit_msgs/ExecuteTrajectory` | 執行已規劃軌跡 |
| `/plan_kinematic_path` | srv `moveit_msgs/GetMotionPlan` | 規劃 |
| `/compute_fk`、`/compute_ik` | srv | 正／逆運動學（KDL） |
| `/compute_cartesian_path` | srv `moveit_msgs/GetCartesianPath` | 直線路徑 |

| `/apply_planning_scene`、`/get_planning_scene` | srv | 場景物件、附著探針、ACM（pcb_probe 使用） |
| `/check_state_validity` | srv `moveit_msgs/GetStateValidity` | 碰撞檢查與接觸物件 |
| `/pcb_probe/markers` | topic `visualization_msgs/MarkerArray`（transient local） | PCB 座標軸、測點、接近線、狀態、序列順序與焊盤狀態 |
| `/pcb_probe/measurements` | topic `std_msgs/String`（JSON） | 第三階段每個焊盤的量測結果（Mock 時 `simulated: true`） |
| `/controller_manager/list_hardware_components` | srv | 安全聯鎖：確認硬體外掛為 mock（雲端實測 `class_type` 欄位） |

規劃群組 `arm`：`base_link` → `tcp_link`；關節 `joint1`…`joint6`。探針工作站以 `tcp_offset` 把 `tcp_link` 放在針尖
（第二階段 `probe_demo` 為 0.110 m；第三階段 `probe_v1_assumed` 為 0.120 m，用 `PROBE_TOOL=probe_v1_assumed`）；
move_group 另載入 `pilz_industrial_motion_planner`（PTP 用於轉移）。
場景物件 id 一律 `wc_` 前綴（pcb_probe 套用場景時會清掉舊的 `wc_*`）；探針附著物件 `wc_probe_tool`、彈簧針頭 `wc_probe_tip`。
舊版 moveit_msgs（GetCartesianPath 沒有速度比例欄位，例如雲端映像 2.2.1）時，任務自動改用 chunked 直線路徑。

## 修改後的最低驗證

```bash
./scripts/build.sh && ./scripts/probe_test.sh     # 含 test.sh（T1–T9）
```

回傳非 0 即視為失敗；把結果（通過數、報告檔名）寫進 `docs/PROGRESS.md`。
只改 `mechanical/` 時的最低驗證：`build.py` 後 `validate.py` 回傳 0。
已知注意：RViz 2 文字標記遇到空白只顯示一個詞，標記文字請用底線；用 `pgrep` 判斷演示是否在跑。
