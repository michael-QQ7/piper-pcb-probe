# PCB 單測點探針任務（第二階段，虛擬 mock）

> 第三階段（KiCad 焊盤擷取、標定、多焊盤探測序列、量測介面）見 [KICAD_SEQUENCE.md](KICAD_SEQUENCE.md)；
> 本文件的單測點任務、設定檔與拒絕條件在第三階段共用（`ProbeTask.plan_target`）。

本文件說明 `src/pcb_probe` 的座標系、設定檔、動作流程、拒絕條件，以及**上機前必須實物標定的參數**。
目前全部只在虛擬機械臂（`mock_components/GenericSystem`）上驗證，**不代表真機行為**。

## 1. 快速使用

```bash
./scripts/probe_demo.sh                       # TP1：上方 → 沿法線直線接近 → 停在 2 mm 間隙 → 原路回撤 → 回起點
./scripts/probe_demo.sh --point TP3 --dwell 3 # 指定測點、停留 3 秒
./scripts/probe_demo.sh --variant blocked     # 障礙物擋住接近路徑 → 拒絕執行（exit 2）
./scripts/probe_demo.sh --variant far_board   # PCB 在工作範圍外 → 不可達，拒絕執行（exit 2）
./scripts/probe_demo.sh --stop                # 停止演示
./scripts/probe_test.sh                       # 驗收：單元測試 + P1–P7 + 第一階段 T1–T9
```

RViz：<http://localhost:6080/vnc.html?autoconnect=1&resize=remote>。演示會保持執行，可重複呼叫 `probe_demo.sh`。
其他機型：`PROBE_ROBOT=piper ./scripts/probe_demo.sh`（`piper`、`piper_x`、`piper_l`、`piper_h` 已實測；`airbot_play` 未實測）。

| 正常：針尖停在 TP1 上方 2 mm | 障礙物擋住：拒絕執行、手臂未動 |
|---|---|
| ![TP1](images/rviz_probe_tp1_stop.png) | ![blocked](images/rviz_probe_tp1_blocked.png) |

## 2. 座標系

| 座標系 | 定義 | 來源 |
|---|---|---|
| `base` | 機型設定的 `base_frame`（PiPER 系列為 `base_link`：底座底面中心，z 朝上）。單臂階段當作工作站世界座標 | URDF |
| `pcb` | 原點在 PCB **左下角、頂面**（對應 Gerber / 貼片座標原點），x 沿板長、y 沿板寬、z = 板面外法線 | `scenes/*.yaml` 的 `pcb.pose`（T_base_pcb）|
| `flange` | 機型設定的 `flange_link`（PiPER 系列 `link6`：原點 = 法蘭面中心，z 垂直法蘭朝外；由 `link6.stl` 的 z 上限 = 0 實測確認） | URDF |
| `tip`（TCP）| 探針針尖。工具 z 軸沿探針、由法蘭指向針尖 | `tools/*.yaml` 的 `tip_xyz_rpy`（T_flange_tip）|
| `ik_link` | MoveIt 規劃群組末端。PiPER 系列用官方 `tcp_offset` 把 `tcp_link` 放到針尖（`tcp.mode: launch_arg`）；不支援 TCP 偏移的機型用 `compose`，任務自行合成 T_ik_tip | 機型設定 |

測點 i 在 base 座標：`p = T_base_pcb · p_pcb`，法線 `n = R_base_pcb · n_pcb`。
針尖姿態：`z_tool = -n`（指向板面），`x_tool` = PCB x 軸投影後繞 `z_tool` 轉 `yaw`。探針軸對稱，
`yaw` 是冗餘自由度，任務依序嘗試 `yaw_candidates_deg`（依關節距離排序），選第一個全部檢查都通過的解。

## 3. 動作流程

```
起點 ──[轉移：Pilz PTP，失敗改 OMPL]──► 預接近點 hover（測點沿法線外 gap + approach_distance = 42 mm）
     ──[直線接近：compute_cartesian_path，avoid_collisions=true]──► 停止點 stop（測點沿法線外 gap = 2 mm）
     ──[停留 dwell_s]──
     ──[回撤：接近軌跡逐點反向]──► hover ──[回起點：轉移軌跡反向]──► 起點
```

* **先規劃、全部驗證通過才執行**；回撤與回起點是已驗證軌跡的時間反轉（同一組關節點），因此「沿原路徑」且無需重新規劃。
* 碰撞檢查全程開啟：IK（`avoid_collisions`）、Cartesian（`avoid_collisions`）、轉移軌跡逐點與 0.02 rad 內插檢查（`/check_state_validity`）。
* 直線度以**獨立 URDF FK**（不經 MoveIt）在相鄰軌跡點之間做關節內插檢查。

### 拒絕條件（原因碼）

| 原因碼 | 何時 | exit |
|---|---|---|
| `CONFIG_INVALID` | 測點不在板面範圍、設定檔欄位錯誤 | 1 |
| `SYSTEM_NOT_READY` | move_group / 控制器 / joint_states 未就緒；獨立 FK 與 MoveIt FK 不一致 | 1 |
| `SCENE_MISSING` | 規劃場景缺少工作台 / PCB / 夾具 / 探針，或有其他變體的殘留物件 | 1 |
| `TCP_MISMATCH` | `tcp.mode: launch_arg` 但 `ik_link` 不在針尖（例如用一般 `sim.sh` 啟動） | 1 |
| `START_STATE_INVALID` | 目前狀態已碰撞 | 2 |
| `TARGET_UNREACHABLE` | 停止位姿在所有 yaw 下 IK 無解（附針尖目標距底座距離） | 2 |
| `HOVER_UNREACHABLE` / `HOVER_IN_COLLISION` | 預接近位姿無解 / 全部碰撞（附接觸物件） | 2 |
| `APPROACH_BLOCKED` | 直線路徑 fraction < 1 且下一步碰撞（附接觸物件、受阻高度） | 2 |
| `APPROACH_INCOMPLETE` | 直線路徑 fraction < 1 但非碰撞（IK、關節限位、奇異） | 2 |
| `APPROACH_DEVIATION` | 針尖偏離直線 > 0.5 mm、姿態 > 0.01 rad、關節跳變 > 0.05 rad、終點誤差 > 0.5 mm | 2 |
| `TRANSFER_PLAN_FAILED` | 所有規劃器都找不到無碰撞轉移路徑 | 2 |
| `EXECUTION_FAILED` | 執行時控制器回報失敗 | 3 |
| `HARDWARE_NOT_ALLOWED` / `SAFETY_CHECK_FAILED` | （第三階段序列）非模擬硬體、hardware 模式、無法確認硬體 | 4 |
| `CONTACT_NOT_DETECTED` | （第三階段序列）到達接觸點但接觸監測未確認 | 3 |

拒絕時不送出任何軌跡（報告中 `motion.trajectories_sent = 0`）。

## 4. 設定檔（`src/pcb_probe/config/`）

| 檔案 | 內容 | 與機型有關 |
|---|---|---|
| `robots/<robot>.yaml` | 規劃群組、base / ik / 法蘭 link、關節名、joint_states topic、控制器、launch 套件 / 檔名 / 參數、TCP 設定方式、工具與底座允許接觸的 link | **是**（唯一機型專屬處） |
| `tools/<tool>.yaml` | 探針相對法蘭的圓柱段幾何與針尖 `tip_xyz_rpy` | 安裝介面有關 |
| `scenes/<scene>.yaml` | 工作台、PCB 位姿與尺寸、測點與法線、高元件、夾具、場景變體（`nominal` / `blocked` / `far_board`） | 否 |
| `task/<task>.yaml` | 間隙、接近距離、步長、速度比例、yaw 候選、驗證容差、轉移規劃器順序 | 否 |

新增機型：複製一份 `robots/*.yaml`、改名稱與 launch，執行 `PROBE_ROBOT=<name> ./scripts/probe_test.sh --skip-base`。
任務程式（`pcb_probe/task.py`）不含任何機型名稱。

## 5. 需要實物標定的參數（目前全是演示值）

| 參數 | 位置 | 目前值 | 標定方式建議 |
|---|---|---|---|
| 探針針尖相對法蘭 `tip_xyz_rpy` | `tools/probe_demo.yaml` | `[0, 0, 0.110, 0, 0, 0]` | 量測轉接件 + 探針長度；以固定尖點做多姿態 TCP 標定（4 點法）；量測針偏擺 |
| 探針各段半徑與長度 | `tools/probe_demo.yaml` | Ø44×15 / Ø12×70 / Ø2×25 mm | 依實際轉接座與探針規格書 |
| 彈簧探針行程 / 接觸壓縮量 | 未建模 | — | 第一版不接觸（停在 2 mm），接觸階段再加 |
| PCB 位姿 T_base_pcb | `scenes/pcb_demo.yaml` `pcb.pose` | xyz `[0.22, -0.04, 0.0216]` | 視覺定位（基準點 fiducial）或探針觸碰三點標定 |
| 板尺寸、板厚 | `pcb.board.size` | 100 × 80 × 1.6 mm | 依 Gerber 與實測 |
| 測點座標 / 法線 | `pcb.test_points` | TP1–TP4（演示） | 由 Gerber / 測點表匯入，再加 PCB 定位補償 |
| 高元件、夾具壓條、底板 | `pcb.components`、`fixture` | 演示尺寸 | 依夾具圖面與實物量測 |
| 工作台桌面高度與範圍 | `table` | 桌面 z = 0（與底座底面重合） | 量測底座安裝面與桌面 |
| 機械臂底座在工作站的位姿 | 未設定（base 即世界） | 單位矩陣 | 雙臂階段需要：兩台底座相對工作站座標 |
| 停止間隙、接近距離、速度 | `task/single_point.yaml` | 2 mm / 40 mm / 5 % | 依探針與量測需求調整 |

## 6. 已知限制

* mock 硬體指令即狀態，執行誤差為 0；量到的 2.0005 mm 間隙誤差只反映 IK 收斂容差，不代表真機定位精度。
* `compute_cartesian_path` 回傳的軌跡已被時間參數化重新取樣（40 mm 約 17 點），因此直線度用相鄰點關節內插檢查；控制器實際插補（JTC 樣條）與線性內插仍有差異。
* 場景物件以 `wc_` 前綴辨識，任務每次套用時會移除舊的 `wc_*` 物件；請勿讓其他工具建立同前綴的物件。
* RViz 2（humble）文字標記遇到空白只顯示一個詞（實測），狀態文字改用底線連接。
* 目前只有板面朝上的平放 PCB 與 +z 法線經過測試；設定檔支援傾斜板與自訂法線（單元測試涵蓋幾何），但未做整合測試。
