# 系統架構（PiPER X PCB 自動化電氣檢測系統）

> 本文件描述目前已落地的部分（第一階段：單臂虛擬環境）與規劃中的分層。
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
├──────────────────────────────────────────────────────────────┤
│ 測量        電氣量測儀器驅動（萬用表/探針）              [規劃] │
│ 感知        相機標定、PCB 定位、測試點辨識              [規劃] │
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

## 4. 工作空間結構

```
/Users/q/piper_ws  (= 容器 /ws)
├── compose.yaml               Compose（專案 piper_ws，服務 ros）
├── docker/                    Dockerfile、supervisord、fluxbox、pip 版本鎖定
├── piper.repos                官方原始碼版本鎖定（vcstool）
├── src/agx_arm_ros/           官方驅動（agx_arm_ctrl / msgs / description / moveit）+ agx_arm_urdf 子模組
├── scripts/                   up / shell / setup_sources / build / sim / test
├── tests/sim/                 虛擬驗證腳本（verify_single_arm.py：T1–T9）
├── docs/                      ARCHITECTURE.md、PROGRESS.md、images/
└── build/ install/ log/       colcon 產物、演示日誌 log/sim/、測試報告 log/test/（git 忽略）
```

自行開發的套件之後放在 `src/` 下的獨立目錄（例如 `src/piper_pcb_*`），不修改官方套件；
需要調整官方行為時優先用 launch 參數、overlay 設定或包一層 launch。

## 5. 雙臂與 RDK 的延伸方向 [規劃]

* 官方 launch 已支援 `namespace`，兩台 PiPER X 可用 `namespace:=left` / `namespace:=right` 各自啟動，
  但兩個獨立 move_group 無法做雙臂協同避碰；之後需評估合併成單一 URDF/SRDF（兩個 `arm` 群組 + 一個組合群組）。
* RDK 部署：同為 Ubuntu 22.04 + Humble + arm64，`docker/Dockerfile` 可直接在 RDK 上建置；
  GUI 相關（noVNC）在 RDK 上可移除或改為遠端 RViz。
