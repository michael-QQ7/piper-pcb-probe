# 候選機型核對：松靈 PiPER 系列與 AIRBOT Play

比賽機型與版本待組委會確認。本文件把「**文件 / 原始碼確認**」與「**本機實測**」分開標示。
查核日期 2026-11-26。本機實測環境：Docker `piper_ws/ros:humble-dev`（Ubuntu 22.04 arm64、ROS 2 Humble、MoveIt 2.5.10）。

標記：✅ 本機實測通過｜📄 只讀文件 / 原始碼確認，未執行｜❌ 不可用或缺項｜— 未查到

## 1. 總表

| 項目 | PiPER X | PiPER（原版） | PiPER L | PiPER H | AIRBOT Play |
|---|---|---|---|---|---|
| 官方 ROS 2 倉庫 | agilexrobotics/agx_arm_ros（`ros2` 分支，本機釘選 `747d072`） | 同左 | 同左 | 同左 | DISCOVER-Robotics/AIRBOT-Play-Hardware-with-Moveit2（`feature/humble` @ `7119068`，2025-12-12）📄；README 另指向私有 `git.qiuzhi.tech/.../play_ros2.git` |
| ROS 2 發行版 | Humble ✅ | Humble ✅ | Humble ✅ | Humble ✅ | Humble 📄（README 另要求 Python 3.12，與 Ubuntu 22.04 內建 3.10 不同；只影響硬體 SDK） |
| URDF | agx_arm_urdf（子模組 `680fa92`）`piper_x_description.urdf` ✅ | `piper_description.urdf` ✅ | `piper_l_description.urdf` ✅ | `piper_h_description.urdf` ✅ | `airbot_play_description.urdf`（含 G2 夾爪，無「不帶末端」版本）📄 |
| MoveIt 2 設定 | `agx_arm_moveit`（`arm_type:=piper_x`）✅ | `arm_type:=piper` ✅ | `arm_type:=piper_l` ✅ | `arm_type:=piper_h` ✅ | `airbot_play_movit_config` 0.3.0（Setup Assistant 產生）📄 |
| 規劃群組 / 末端 | `arm`：`base_link`→`tcp_link` ✅ | 同左 ✅ | 同左 ✅ | 同左 ✅ | `airbot_play_g2`：`base_link`→`end_link` 📄 |
| mock 啟動 | `ros2 launch agx_arm_moveit demo.launch.py arm_type:=piper_x`（`mock_components/GenericSystem`）✅ | 同左改 `arm_type` ✅ | ✅ | ✅ | `ros2 launch airbot_play_movit_config demo.launch.py`（`mock_components/GenericSystem`，FakeSystem）📄 **未執行** |
| 控制器 | `arm_controller`（JTC）+ `joint_state_broadcaster` ✅ | 同左 ✅ | ✅ | ✅ | `airbot_play_g2_controller`（JTC）+ `joint_state_broadcaster` 📄 |
| joint_states | `/control/joint_states`（demo 重映射）✅ | 同左 | 同左 | 同左 | `/joint_states` 📄 |
| 規劃器 | OMPL、Pilz、CHOMP ✅ | 同左 | 同左 | 同左 | 只有 OMPL（無 Pilz 設定檔）📄 |
| IK | KDL ✅ | KDL ✅ | KDL ✅ | KDL ✅ | KDL 📄 |
| 末端安裝 / 法蘭 | `link6` 原點 = 法蘭面中心、z 朝外（`link6.stl` z ∈ [-0.0117, 0.0002] m）✅ | `link6`（z ∈ [-0.004, 0]）✅ | `link6`（z ∈ [-0.0067, 0]）✅ | `link6`（z ∈ [-0.0067, 0]）✅ | `link6` → `eef_connect_base_link`（+16 mm）→ G2；`end_link` = `link6` + 0.2466 m 📄 |
| TCP 設定 | launch 參數 `tcp_offset:=[x,y,z,rx,ry,rz]`（相對法蘭）✅ | 同左 ✅ | ✅ | ✅ | 無 TCP 參數；本專案以 `tcp.mode: compose` 自行合成 📄 |
| 真機驅動 | `agx_arm_ctrl` + pyAgxArm（CAN）📄 已安裝未啟用 | 同左；另有舊版 `piper_ros`（`humble` 分支 `017ffef`）+ `piper_sdk`（最新 tag 0.7.0a1）📄 | 同 PiPER X 📄 | 同 PiPER X 📄 | `airbot_play` 節點（FollowJointTrajectory action server，CAN `can0`）需要私有 wheel `airbot_hardware_py` ❌（向求之科技索取）|
| 本專案機型設定 | `robots/piper_x.yaml` ✅ | `robots/piper.yaml` ✅ | `robots/piper_l.yaml` ✅ | `robots/piper_h.yaml` ✅ | `robots/airbot_play.yaml` 📄 未實測 |
| 單測點任務 P1–P7 | ✅ 7/7（`probe_test.sh` 正式驗收） | ✅ 7/7 smoke | ✅ 7/7 smoke | ✅ 7/7 smoke | 未執行（見第 3 節） |

AIRBOT Play 規格（官方規格頁 📄）：6 自由度、臂展 647 mm、穩定負載 1.5 kg、重 3.5 kg、24 V；
關節限位 J1 [-180°, +120°]、J2 [-170°, +10°]、J3 [-5°, +180°]、J4 ±148°、J5 ±100°、J6 ±179°。
（官方 URDF 的限位與規格頁不完全相同，例如 URDF J5 ±1.7628 rad ≈ ±101°，以 URDF 為規劃依據。）

## 2. PiPER 系列：本機實測

* 四個型號共用 `agx_arm_ros`；只改 `arm_type`，同一個 `pcb_probe` 任務、同一份工具與場景設定。
* 報告：`log/test/probe_smoke_{piper,piper_l,piper_h}_20261126-131827.json`（各 7/7）、
  PiPER X 正式驗收見 `docs/PROGRESS.md`。
* 舊版 `agilexrobotics/piper_ros`（`humble` 分支：`piper_description`、`piper_moveit/piper_no_gripper_moveit`、
  `piper_sim`（Gazebo / MuJoCo））只核對了目錄結構，未在本機建置；新專案建議沿用 `agx_arm_ros`（官方仍在更新，
  2026-11-19 有提交）。若比賽指定舊版驅動，需要另寫一份 `robots/*.yaml` 對應其規劃群組與控制器名稱。

## 3. AIRBOT Play：缺項與下一步

已完成（只讀）：從 GitHub API 列出 DISCOVER-Robotics 組織倉庫，淺層 clone `AIRBOT-Play-Hardware-with-Moveit2`
（feature/humble）與 `AIRBOT-Play-Hardware`（main @ `56ea490`）到 `third_party/`（git 忽略），閱讀 URDF / SRDF /
ros2_control / 控制器 / launch，寫出 `robots/airbot_play.yaml` 與 `tools/probe_airbot_g2.yaml`（標記未實測）。

未完成：在容器內以獨立 overlay（`third_party/airbot_ws`，不動主工作空間）編譯 `airbot_play_description` +
`airbot_play_movit_config` 並啟動 mock demo——這一步會執行外部下載的原始碼（CMake、launch），被本機權限設定擋下，
需要使用者同意後才做。預期可行性（依原始碼判斷，未驗證）：

| 缺項 / 風險 | 說明 |
|---|---|
| 需要使用者同意執行外部原始碼 | 編譯與 launch 會執行 AIRBOT 倉庫內的程式 |
| `warehouse_ros_mongo` | `airbot_play_movit_config` 的 exec_depend，humble arm64 無套件；只在 `db:=true` 用到，rosdep 需略過 |
| G2 夾爪寫死在 URDF | 探針必須假設夾在 G2 手指間（`tools/probe_airbot_g2.yaml`），或另做不含夾爪的 URDF |
| 無 TCP 參數 | 已用 `tcp.mode: compose` 處理；`end_link` 姿態相對 `link6` 有旋轉（rpy 1.5708, -1.5708, 0），需實測驗證合成正確 |
| 無 Pilz 設定 | 任務會自動退回 OMPL（轉移路徑非確定性） |
| 真機 SDK 為私有 wheel | `airbot_hardware_py` 需向廠商索取，並要求 Python 3.12；與 mock 無關 |
| 版本 | 倉庫 package 版本多為 0.0.0；以 commit `7119068` 為準 |

## 4. 來源

* AgileX：<https://github.com/agilexrobotics/agx_arm_ros>、<https://github.com/agilexrobotics/agx_arm_urdf>、
  <https://github.com/agilexrobotics/pyAgxArm>、<https://github.com/agilexrobotics/piper_ros>、
  <https://github.com/agilexrobotics/piper_sdk>；TCP 說明：`src/agx_arm_ros/docs/tcp_offset/TCP_OFFSET.md`
* AIRBOT：<https://github.com/DISCOVER-Robotics/AIRBOT-Play-Hardware-with-Moveit2>（feature/humble）、
  <https://github.com/DISCOVER-Robotics/AIRBOT-Play-Hardware>、
  規格 <https://discover-robotics.github.io/docs/latest/AIRBOT-Play/manual/spec/>、
  ROS 1 SDK <https://discover-robotics.github.io/docs/latest/AIRBOT-Play/sdk/ros1>（Noetic / Ubuntu 20.04）
