# 開發進度

## 第一階段：單臂虛擬環境部署（2026-11-26 完成）

範圍：只做 PiPER X 單臂虛擬驗證，不連真機、不做硬體使能、不開發 PCB 檢測業務。

### 已完成

| 項目 | 結果 |
|---|---|
| 既有環境檢查 | Docker Desktop 4.46 / Engine 28.4（arm64）；Compose 專案 `piper_ws`、服務 `ros`；原容器為 `ros:humble-ros-base-jammy`、`sleep infinity`、只有 `.:/ws` 掛載，未裝 MoveIt / RViz；Ubuntu 22.04.5、aarch64、Docker VM 8 CPU / 3.8 GB RAM |
| 鏡像 | 新增 `docker/Dockerfile` → `piper_ws/ros:humble-dev`（以既有 `ros:humble-ros-base-jammy` 為基底，約 3.7 GB） |
| Compose | 保留專案名與服務名；加入 build、`127.0.0.1:6080` noVNC、`shm_size: 1gb`、`init`、`restart: unless-stopped`、`TZ`、`LC_NUMERIC` |
| 原始碼 | `src/agx_arm_ros`（ros2 分支 `747d072`）+ 子模組 `agx_arm_urdf`（`680fa92`），由 `piper.repos` 釘選 |
| SDK | pyAgxArm 1.0.0（commit `d90e234`），python-can 4.6.1（`docker/requirements.txt` 鎖版本） |
| ROS 套件（apt arm64） | moveit 2.5.10、ros2_control 2.54.4、ros2_controllers 2.54.1、rviz2 11.2.30、warehouse_ros_sqlite 等 |
| 編譯 | `colcon build --symlink-install`：agx_arm_msgs、agx_arm_description、agx_arm_ctrl、agx_arm_moveit 4/4 成功；`rosdep check` 全部滿足（略過 `warehouse_ros_mongo`） |
| noVNC | TigerVNC 1.12 + noVNC 1.0 + fluxbox；Mesa llvmpipe OpenGL 4.5；瀏覽器中 RViz 2 正常渲染 |
| 腳本 | `scripts/up.sh`、`shell.sh`、`setup_sources.sh`、`build.sh`、`sim.sh`、`test.sh` |
| 測試 | `tests/sim/verify_single_arm.py`（T1–T9） |

### 實際測試結果（虛擬，`arm_type:=piper_x effector_type:=none`）

報告檔：`log/test/sim_verify_20261126-033254.json`（`./scripts/test.sh` 自行啟動 headless 演示、驗證、關閉）。
同一套測試另外在「RViz 演示執行中」模式跑過（`sim_verify_20261126-032909.json`），以及開發期兩次，皆 9/9 通過。

| 測試 | 結果 | 關鍵數據 |
|---|---|---|
| T1 系統健康 | PASS | move_group / controller_manager / robot_state_publisher 在線；arm_controller、joint_state_broadcaster = active；6 軸 joint_states |
| T2 六軸關節運動 | PASS | 每軸自 READY `[0,1,-1,0,0,0]` 各 ±0.4 rad（限位內 0.05 rad 餘量）並返回，經 `/arm_controller/follow_joint_trajectory`，最大到位誤差 0.0 rad（mock 硬體） |
| T3 正運動學 | PASS | 30 組隨機關節角，MoveIt `/compute_fk` 與獨立 numpy URDF FK 比對：位置誤差 < 1e-15 m、姿態誤差 < 3e-8 rad；零位 tcp_link = (0.0966, 0, 0.2168) m |
| T4 逆運動學 | PASS | 30 組（種子加 ±0.3 rad 擾動），KDL IK 成功率 100%，FK 反算誤差 ≤ 9.8e-6 m / 2.8e-6 rad |
| T5 關節空間規劃 | PASS | OMPL RRTConnect，規劃 ~16 ms，9 點，0.8 s |
| T6 位姿目標規劃 | PASS | 目標 (0.2905, -0.1041, 0.3858) m，規劃 ~14 ms |
| T7 虛擬軌跡執行 | PASS | `/execute_trajectory` 成功；TF 末端誤差 0.47 mm / 0.0031 rad（在目標約束容差 0.5 mm / 0.005 rad 內） |
| T8 Plan & Execute | PASS | `/move_action` 回 READY，最終誤差 0.00096 rad（約束容差 1e-3） |
| T9 直線路徑 | PASS | `/compute_cartesian_path` 垂直下降 30 mm，10% 速度，fraction 1.0，11 點 0.97 s；終點誤差 6.9 µm；直線偏差（含點間關節內插）8.3 µm |

RViz GUI 手動驗證（經 Mac 瀏覽器 noVNC）：Goal State 選 `<random valid>` → **Plan & Execute** → move_group 日誌
`Completed trajectory execution with status SUCCEEDED`、`Solution was found and executed`，RViz 顯示 “Executed”。截圖：`docs/images/rviz_novnc_plan_execute.jpg`。

`colcon test`（官方套件內建 lint）：19 項、8 項失敗，全部在 `agx_arm_description`（`display.launch.py` 缺 copyright 標頭、flake8 行長 E501 等），屬上游風格問題，不影響功能，未修改官方原始碼。

### 尚未驗證

* 任何真機功能：`agx_arm_ctrl` 驅動、CAN（`can_activate.sh`）、pyAgxArm 與真實手臂通訊、硬體使能、實際運動精度與速度。
* `effector_type:=agx_gripper`（夾爪）與 revo2 靈巧手的 MoveIt 設定（本階段只測 `none`）。
* 雙臂（兩個 namespace 或合併 URDF）與雙臂避碰。
* Pilz 工業規劃器（已安裝，未測）、MoveIt Servo、碰撞場景（PCB 治具模型）。
* 在 RDK 上建置與執行。

### 已知問題與限制

1. **網路**：本機到 `packages.ros.org` 實測約 10 KB/s、`ports.ubuntu.com` 多次卡死 15 分鐘。Compose 預設改用
   `mirrors.aliyun.com/ros2/ubuntu` 與 `mirror.twds.com.tw/ubuntu-ports`（apt 仍以官方 GPG 金鑰驗證簽章）。
   改回官方來源：`ROS_APT_MIRROR= UBUNTU_APT_MIRROR= docker compose build ros`。
2. **apt 版本未鎖死**：ROS apt 倉庫只保留最新版，重建鏡像可能取得較新的 patch 版本；本階段實測版本見上表。
   需要完全凍結時可 `docker save piper_ws/ros:humble-dev` 備份。
3. **`warehouse_ros_mongo` 無 arm64 套件**：不要使用 `demo.launch.py db:=true`。
4. **mock 硬體理想化**：`mock_components/GenericSystem` 指令即狀態，T2 誤差為 0，不代表真機跟隨誤差。
5. **RViz 軟體渲染**：llvmpipe，無 GPU；Docker VM 只有 3.8 GB RAM，之後加入感知（點雲/影像）時可能需要調高 Docker Desktop 記憶體。
6. **noVNC 無密碼**：只綁 `127.0.0.1`，請勿改成對外開放。
7. RViz 中 `Action server: /recognize_objects not available` 錯誤訊息為 MoveIt 物件辨識功能未啟用的正常提示。
8. 透過 noVNC 操作 Qt 下拉選單時畫面更新約有 0.5–1 s 延遲（軟體渲染 + VNC），屬正常。

### 環境變更紀錄

* 原 `piper_ws-ros-1` 容器（只有 apt 索引與 pycache 差異）已先 `docker commit` 為 `piper_ws/ros:pre-phase1-backup`，再由 Compose 依新設定重建。
  原始 `compose.yaml` 保存在本倉庫第一個 git commit。
* 未刪除任何既有鏡像、容器、Volume；未推送任何遠端倉庫。

## 下一階段建議（第二階段）

1. **PCB 工作站虛擬場景**：在 MoveIt planning scene 加入工作台、PCB 治具、探針工具的碰撞模型；以 `tcp_offset` 定義探針尖端 TCP。
2. **探針下壓運動原語**：基於 T9 的 Cartesian path 建立「接近 → 直線下壓 → 停留 → 抬起」的動作服務（自建套件，例如 `src/piper_pcb_motion`），並納入自動測試。
3. **雙臂虛擬模型**：評估以官方 xacro 組合兩台 PiPER X（左右 namespace 或單一 move_group 多群組），驗證雙臂避碰。
4. **真機前置（需批准後才執行）**：閱讀 `agx_arm_ctrl` 與 pyAgxArm 的使能、限速、急停流程，撰寫真機安全檢查清單；以 `follow:=true` + `auto_control_gate:=true` 作為第一次上機配置。
5. **RDK 移植**：在 RDK 上直接用 `docker/Dockerfile` 建置（移除 noVNC 部分），驗證 CAN 介面與即時性。
