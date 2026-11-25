# AGENTS.md — 給 AI 代理（Codex、Claude Code 等）與人工開發者的接手指南

本檔是工作規則的唯一來源；`CLAUDE.md` 透過 `@AGENTS.md` 引用本檔。

## 專案

雙 AgileX PiPER X 六軸機械臂的 PCB 自動化電氣檢測系統。目前階段與進度見 `docs/PROGRESS.md`，架構見 `docs/ARCHITECTURE.md`。

## 硬性規則

1. **只允許虛擬機械臂測試。** 不啟動 `agx_arm_ctrl` 的真機 launch（`start_single_agx_arm*.launch.py`、`agx_arm_ctrl_single`），
   不執行 `can_activate.sh`、不設定 CAN 介面、不做硬體使能／運動。需要時先取得使用者批准。
2. 不刪除既有容器、鏡像、Volume 或原始碼；不修改 macOS 全域設定；不降低系統安全性
   （例如不要把 noVNC 埠改綁 `0.0.0.0`）。
3. 可以用 Git 在本機管理版本，**未經授權不得推送到任何遠端**。
4. 不假設未經驗證的 SDK API、Topic、Action、關節參數；以官方原始碼與實測為準。
5. 不把未執行的測試寫成成功，不把虛擬驗證等同真機驗證。
6. 不同討論串／代理不要同時修改同一份核心設定（`compose.yaml`、`docker/Dockerfile`、`piper.repos`）。
7. 每完成一個階段，更新 `CLAUDE.md`／`AGENTS.md`、`README.md`、`docs/ARCHITECTURE.md`、`docs/PROGRESS.md`。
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

## 常用命令（Mac 終端機，於專案根目錄）

```bash
./scripts/up.sh            # 啟動容器 + noVNC（http://localhost:6080/vnc.html?autoconnect=1&resize=remote）
./scripts/build.sh         # rosdep check + colcon build --symlink-install
./scripts/sim.sh           # PiPER X 單臂 MoveIt 2 虛擬演示（RViz 顯示在 noVNC）
./scripts/sim.sh --detach --headless   # 背景、無 RViz
./scripts/sim.sh --stop
./scripts/test.sh          # 虛擬驗證 T1–T9，報告 log/test/sim_verify_*.json
./scripts/shell.sh         # 進入容器
```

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

規劃群組 `arm`：`base_link` → `tcp_link`；關節 `joint1`…`joint6`。

## 修改後的最低驗證

```bash
./scripts/build.sh && ./scripts/test.sh
```

`test.sh` 回傳非 0 即視為失敗；把結果（通過數、報告檔名）寫進 `docs/PROGRESS.md`。
