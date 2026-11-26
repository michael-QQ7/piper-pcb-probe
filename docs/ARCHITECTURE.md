# 系統架構（PiPER X PCB 自動化電氣檢測系統）

> 本文件描述目前已落地的部分（第一階段：單臂虛擬環境；第二階段：單測點探針任務；末端執行器 CAD v0.1）與規劃中的分層。
> 標記 **[已實作]** 的部分已有實際測試，**[規劃]** 的部分尚未開發。

## 1. 執行環境

```
Mac (Apple M2, arm64) ── Docker Desktop (linux/arm64 VM)
 └─ Compose 專案 piper_ws / 服務 ros
     image: piper_ws/ros:humble-dev   (FROM ros:humble-ros-base-jammy)
     ├─ /ws  ⇐ bind mount ⇐ /Users/q/piper_ws（原始碼與 build/install/log 都在宿主機）
     ├─ supervisord
     │   ├─ Xvnc :1  (TigerVNC, 1600x900, 只聽容器內 localhost:5901)
     │   ├─ fluxbox  (視窗管理器)
     │   └─ websockify/noVNC :6080  ──► 宿主機 127.0.0.1:6080
     └─ ROS 2 Humble 節點（由 scripts/sim.sh 或 ros2 launch 啟動）
```

| 項目 | 選擇 | 理由 |
|---|---|---|
| 基礎鏡像 | `ros:humble-ros-base-jammy`（沿用既有） | 官方 arm64 鏡像，與 RDK 目標系統同為 Ubuntu 22.04 + Humble |
| ROS 套件 | apt 二進位（arm64） | 不需自行編譯 MoveIt 2；版本由 ROS apt 倉庫提供 |
| 原始碼版本 | `piper.repos`（vcstool）釘選 commit | 可重現；官方倉庫有自己的 git 歷史，不混入本倉庫 |
| pyAgxArm | pip 安裝釘選 commit `d90e234` | 官方 SDK 無 apt 套件；`docker/requirements.txt` 鎖定 python-can 等版本 |
| GUI | TigerVNC + noVNC，Mesa llvmpipe 軟體渲染 | Docker Desktop on macOS 無 GPU 直通，也沒有 X11；瀏覽器即可操作 |
| 埠號 | 只綁 `127.0.0.1:6080` | VNC 無密碼，避免區網暴露 |
| apt 來源 | 建置參數 `ROS_APT_MIRROR` / `UBUNTU_APT_MIRROR`（compose 預設鏡像站） | 官方來源在本機網路過慢或卡死；簽章仍由官方 GPG 金鑰驗證，設為空字串即回到官方 |

## 2. 軟體分層

```
┌──────────────────────────────────────────────────────────────┐
│ 應用層      PCB 檢測流程 UI / 報表                     [規劃] │
├──────────────────────────────────────────────────────────────┤
│ 任務決策    檢測任務排程、雙臂協調、故障處理            [規劃] │
│             單測點探針任務 pcb_probe（接近 / 回撤 / 拒絕）[已實作] │
├──────────────────────────────────────────────────────────────┤
│ 測量        電氣量測儀器驅動（萬用表/探針）              [規劃] │
│ 感知        相機標定、PCB 定位、測試點辨識              [規劃] │
│ 工作站模型  工作台 / PCB / 夾具 / 探針碰撞模型、PCB 座標系 [已實作，演示值] │
├──────────────────────────────────────────────────────────────┤
│ 運動規劃    MoveIt 2 move_group（OMPL / Pilz / KDL IK） [已實作] │
│             agx_arm_moveit（官方，arm_type 參數化）             │
├──────────────────────────────────────────────────────────────┤
│ 控制        ros2_control controller_manager             [已實作] │
│             arm_controller = JointTrajectoryController         │
│             joint_state_broadcaster                            │
├──────────────────────────────────────────────────────────────┤
│ 硬體抽象    虛擬：mock_components/GenericSystem          [已實作] │
│             真機：agx_arm_ctrl（官方，pyAgxArm + CAN） [已安裝，未啟用] │
├──────────────────────────────────────────────────────────────┤
│ 模型        agx_arm_description + agx_arm_urdf（piper_x） [已實作] │
└──────────────────────────────────────────────────────────────┘
```

## 3. 第一階段資料流（單臂虛擬演示）

驗證方式：`tests/sim/verify_single_arm.py` 只透過 MoveIt / ros2_control 的公開介面操作，
FK 另以 numpy 依 `robot_description` 獨立計算比對，不依賴 MoveIt 內部實作。

`ros2 launch agx_arm_moveit demo.launch.py arm_type:=piper_x effector_type:=none`

```
                 /move_action, /execute_trajectory, /plan_kinematic_path,
 RViz2 MotionPlanning ─┐   /compute_fk, /compute_ik, /compute_cartesian_path
 tests/sim/verify_*.py ┴──► move_group ──(FollowJointTrajectory)──► /arm_controller
                              ▲                                        │
                              │ /control/joint_states                  ▼
                              └──── joint_state_broadcaster ◄── ros2_control_node
                                    (joint_states 重映射為                (GenericSystem：
                                     control_topic)                      命令直接回寫狀態)
 robot_state_publisher ◄── /control/joint_states ──► /tf (base_link … link6 → tcp_link)
```

重點：

* 官方 demo 把 `ros2_control_node` 的 `joint_states` 重映射到 `control_topic`（預設 `/control/joint_states`）。
  接上真機時，`agx_arm_ctrl` 訂閱同一個 topic 把插值後的關節指令送往 CAN，
  因此虛擬與真機共用同一條 MoveIt → ros2_control 管線，只差最底層。
* `follow:=false`（預設）時 move_group 以 `/control/joint_states` 為目前狀態；真機時改 `follow:=true`
  讀取 `/feedback/joint_states`。
* 規劃群組 `arm`：`base_link` → `tcp_link`（`link6` + `tcp_offset`）。IK 為 KDL。

## 4. 第二階段：單測點探針任務（`src/pcb_probe`）[已實作，虛擬]

細節見 [PCB_PROBE.md](PCB_PROBE.md)，機型核對見 [ROBOT_MODELS.md](ROBOT_MODELS.md)。

### 4.1 機型與任務分離

```
config/robots/<robot>.yaml ──► RobotProfile（規劃群組、base/ik/法蘭 link、關節、控制器、launch、TCP 方式）
config/tools/<tool>.yaml   ──► ProbeTool（相對法蘭的圓柱段 + 針尖 T_flange_tip）
config/scenes/<scene>.yaml ──► Scene（T_base_pcb、板、測點與法線、元件、夾具、工作台、變體）
config/task/<task>.yaml    ──► 任務參數（間隙、接近距離、速度、驗證容差、規劃器順序）
                                   │
launch/probe_sim.launch.py ── 依 RobotProfile.launch include 官方 demo（mock），tcp_offset ← ProbeTool
                                   │                          （RViz 另加 /pcb_probe/markers）
pcb_probe.task.ProbeTask ──（只透過 RobotProfile 取得機型資訊）──► pcb_probe.moveit_io.MoveItIO
                                                                  （move_group 標準服務 / action）
```

`task.py` 沒有任何機型名稱；換機型 = 換一份 `robots/*.yaml`。PiPER / PiPER X / PiPER L / PiPER H 已實測，AIRBOT Play 只寫了設定（未實測）。

### 4.2 資料流

```
probe_task / verify_probe_task.py
  ├─ /apply_planning_scene  工作台、PCB、元件、夾具（world）＋ 探針（AttachedCollisionObject@flange）＋ ACM(底座↔工作台)
  ├─ /compute_fk            T_flange_ik 實測 → 檢查 TCP = 針尖（launch_arg）或合成 T_ik_tip（compose）
  ├─ /compute_ik            停止位姿（可達性）、預接近位姿（avoid_collisions）；yaw 候選
  ├─ /compute_cartesian_path 預接近 → 停止，avoid_collisions，fraction 必須 = 1
  ├─ /plan_kinematic_path   起點 → 預接近：Pilz PTP，失敗改 OMPL
  ├─ /check_state_validity  逐點與內插碰撞檢查；拒絕時找出接觸物件
  ├─ /execute_trajectory    transfer → approach → (dwell) → retract(=approach 反向) → return(=transfer 反向)
  └─ /pcb_probe/markers     PCB 座標軸、測點、法線、接近線、狀態文字（RViz）
```

### 4.3 測試分層

| 層 | 檔案 | 需要 ROS | 內容 |
|---|---|---|---|
| 單元 | `src/pcb_probe/test/test_geometry.py` | 否 | 變換、測點位姿、軌跡反轉、設定檔與全部機型設定可載入 |
| 任務驗收 | `tests/sim/verify_probe_task.py` | 是（探針工作站） | P1–P7：場景 / TCP、碰撞檢查有效、正常接近回撤、其他測點、障礙拒絕、不可達拒絕、板外測點 |
| 回歸 | `tests/sim/verify_single_arm.py` | 是（預設 demo） | 第一階段 T1–T9 |

## 4A. 末端執行器機械設計（`mechanical/`）[已實作，CAD 與幾何驗證]

與 ROS 執行環境分開：在宿主機專案內 venv 以 CadQuery（OpenCascade）建模，不進容器。細節見 [END_EFFECTOR.md](END_EFFECTOR.md)。

```
params/piperx_interface.yaml ─┐  官方介面（status: manual / mesh / pending + 來源）
params/probe_tool_v01.yaml ───┤  自行設計參數（status: design / pending）
                              ▼
piper_ee.interface   J6 輸出端 / 殼體參考件、官方法蘭（依手冊圖）
piper_ee.probe_tool  底座（flange / direct）+ 軸套、探針桿、針座、探針佔位、定位銷 ── link6 座標
piper_ee.assembly    STEP 組合件 / 單件（固定時間戳）、STL、BOM、候選碰撞模型（pcb_probe tools/*.yaml 格式）、預覽圖
piper_ee.checks      ◄── 官方網格 agx_arm_urdf/piper_x/meshes/{link5,link6,flange}.stl（交叉核對、全行程間隙）
                     ◄── src/pcb_probe/config/tools/probe_demo.yaml（比對第二階段碰撞模型）
build.py → export/   validate.py → log/mechanical/validate_*.json
```

與第二階段的介面只有一個：產生的 `export/<variant>/*.tool.yaml`（與 `src/pcb_probe/config/tools/` 同格式），
需人工放入 pcb_probe 並重跑 `probe_test.sh`；`mechanical/` 不會自動修改 ROS 設定。

## 5. 工作空間結構

```
/Users/q/piper_ws  (= 容器 /ws)
├── compose.yaml               Compose（專案 piper_ws，服務 ros）
├── docker/                    Dockerfile、supervisord、fluxbox、pip 版本鎖定
├── piper.repos                官方原始碼版本鎖定（vcstool）
├── src/agx_arm_ros/           官方驅動（agx_arm_ctrl / msgs / description / moveit）+ agx_arm_urdf 子模組
├── src/pcb_probe/             自建：探針任務（pcb_probe/*.py、launch/、config/robots|tools|scenes|task、test/）
├── scripts/                   up / shell / setup_sources / build / sim / test / probe_demo / probe_test
├── tests/sim/                 虛擬驗證腳本（verify_single_arm.py：T1–T9；verify_probe_task.py：P1–P7）
├── mechanical/                末端執行器 CAD（params/、piper_ee/、build.py、validate.py、export/、vendor/；.venv 與手冊 PDF git 忽略）
├── third_party/               外部參考原始碼（AIRBOT，只讀，git 忽略）
├── docs/                      ARCHITECTURE.md、PROGRESS.md、PCB_PROBE.md、ROBOT_MODELS.md、END_EFFECTOR.md、images/
└── build/ install/ log/       colcon 產物、演示日誌 log/sim/、測試報告 log/test/、探針演示報告 log/probe/（git 忽略）
```

自行開發的套件放在 `src/` 下的獨立目錄（目前 `src/pcb_probe`），不修改官方套件；
需要調整官方行為時優先用 launch 參數、overlay 設定或包一層 launch。

## 6. 雙臂與 RDK 的延伸方向 [規劃]

* 官方 launch 已支援 `namespace`，兩台 PiPER X 可用 `namespace:=left` / `namespace:=right` 各自啟動，
  但兩個獨立 move_group 無法做雙臂協同避碰；之後需評估合併成單一 URDF/SRDF（兩個 `arm` 群組 + 一個組合群組）。
* 雙臂時 `scenes/*.yaml` 需要加入兩台底座在工作站中的位姿；目前 base 座標即世界座標。
* RDK 部署：同為 Ubuntu 22.04 + Humble + arm64，`docker/Dockerfile` 可直接在 RDK 上建置；
  GUI 相關（noVNC）在 RDK 上可移除或改為遠端 RViz。
