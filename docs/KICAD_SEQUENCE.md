# 第三階段：KiCad 焊盤 → 自動探針定位與多焊盤探測序列（虛擬 / dry-run）

本文件說明 `src/pcb_probe` 第三階段新增的模組：KiCad 解析、座標轉換與標定、探針工具模型（YAML + URDF/Xacro）、
多焊盤探測序列節點、量測介面與安全聯鎖。**全部只在虛擬機械臂（mock）與 dry-run 驗證，不代表真機行為**；
量測結果全部是 Mock（報告中 `simulated: true`），不是硬體量測。

第二階段（單測點、`probe_demo` 工具、`single_point` 任務、`pcb_demo` 場景）完全保留，P1–P7 驗收不變。

## 1. 快速使用

```bash
./scripts/sequence_demo.sh                           # dry-run（預設）：17 個焊盤逐點規劃與驗證，不動手臂
./scripts/sequence_demo.sh --mode sim                # 模擬執行：安全高度 → 低速接近 → 接觸 → 模擬量測 → 回撤 → 回起點
./scripts/sequence_demo.sh --mode sim --points TP1.1 R2.1 U1.1
./scripts/sequence_demo.sh --sequence kicad_bottom   # 反面（翻面放置）場景 dry-run
./scripts/sequence_demo.sh --stop
./scripts/probe_test.sh                              # 驗收：unit + P1–P7 + S1–S8 + T1–T9
```

不需要 ROS 的工具（宿主機 / 雲端 venv 皆可，`PYTHONPATH=src/pcb_probe`）：

```bash
python3 -m pcb_probe.kicad_cli src/pcb_probe/config/boards/pcb_demo.kicad_pcb --refs 'TP*' R1 --side top \
    --json log/pads.json --csv log/pads.csv --svg log/pads.svg       # 焊盤擷取 + 視覺化
python3 -m pcb_probe.calibration_cli fit --board boards/pcb_demo.kicad_pcb --fiducials FID1 FID2 FID3 \
    --measured calib/pcb_demo_measured_synthetic.yaml --out log/cal.yaml   # 基準點標定
python3 -m pcb_probe.reach_cli --scene pcb_kicad_demo --tool probe_v1_assumed --report log/reach.json  # 離線可達性
```

ROS 環境中同名命令：`ros2 run pcb_probe kicad_pads | pcb_calibrate | probe_reach | probe_sequence`。

## 1A. RViz 2 操作與演示

1. Mac：`./scripts/sequence_demo.sh --mode sim`（工作站未啟動時會以 `PROBE_TOOL=probe_v1_assumed` 啟動，含 RViz）。
2. 瀏覽器開 <http://localhost:6080/vnc.html?autoconnect=1&resize=remote>。
3. RViz 中可見：藍色探針（120 mm 假設工具）、彈簧針頭（黃）、PCB / 夾具 / 元件碰撞模型（C1 藍圓柱、J1、U1）、
   **PCB probe markers**：焊盤（綠 = pass、紫 = 被拒絕、藍 = dry-run 規劃通過）、橘色虛線 = 探測順序、目標焊盤法線與接近線、狀態文字
   （`RUN_<焊盤>:_approach` → `OK_<焊盤>_pass` … → `DONE_sim_pass=…_refused=…`）。
4. 視角：滾輪縮放、Shift + 左鍵拖曳平移、左鍵拖曳旋轉；MotionPlanning → Scene Objects 可看 `wc_*` 物件與附著的 `wc_probe_tool` / `wc_probe_tip`。
5. 量測結果：另開終端 `./scripts/shell.sh` → `ros2 topic echo /pcb_probe/measurements`（每筆 JSON，`simulated: true`）。
6. 只看探針 URDF / TF（不開 MoveIt）：先 `./scripts/sequence_demo.sh --stop`，再
   `ros2 launch pcb_probe probe_tool_view.launch.py tool:=probe_v1_assumed`（RobotModel + TF：probe_mount / probe_tool / probe_tip / probe_tcp）。

以下為雲端（Xvfb + `--network none` 容器）實際擷取的 RViz 畫面（sim 模式，6 個焊盤，C1.1 被拒絕）：

| 接近 U1.1（SOIC 45°）→ 接觸 → 下一點 TP1.1 / R2.1 | U1.1 接觸（針頭壓縮 0.5 mm） |
|---|---|
| ![storyboard](images/rviz_seq_storyboard.jpg) | ![contact](images/rviz_seq_contact_u1.jpg) |

序列報告附帶的板子 SVG（`log/probe/seq_*.svg`；sim 17 點：綠 = pass，紫 = C1 被拒絕，橘線與編號 = 最佳化後的探測順序）：

![sequence](images/kicad_demo_sequence.png)

## 2. 模組與資料流

```
KiCad .kicad_pcb ──kicad_pcb.py──► Board / Footprint / Pad（KiCad 座標 → pcb 座標，正反面、網路、可探測面）
        │                          └─ kicad_cli.py（JSON / CSV / SVG）、kicad_viz.py（SVG）
        ▼  scenes/<scene>.yaml 的 pcb.kicad {file, origin, select}
config.load_scene ──► Scene.test_points（名稱 REF.PAD，pcb 座標 + 法線 + meta）
        ▲  pcb.pose {calibration: calib/*.yaml} ◄── calibration.py（fiducial / planar / manual / pivot）
        │
sequence_cli.py（probe_sequence 節點）
  ├─ SequenceRunner（sequence.py）
  │    ├─ ordering.py        最近鄰 + 2-opt 排序；assign_arms（雙臂預留）
  │    ├─ safety.py          authorize(mode, ros2_control 硬體元件)；ContactMonitor（虛擬 / 預留真實）
  │    ├─ ProbeTask（task.py，第二階段共用）
  │    │     plan_target：IK（yaw 候選）→ 直線接近（server 或 chunked）→ 驗證 → 轉移（Pilz PTP → OMPL）
  │    │     execute：transfer → approach →（接觸 + 量測回呼）→ retract
  │    └─ measurement.py     MeasurementInterface / MockMeasurement（預留 SCPI 萬用表、ADC）
  └─ 報告 JSON + 量測 CSV + 板子 / 順序 SVG；/pcb_probe/measurements（std_msgs/String，JSON）；/pcb_probe/markers
```

## 3. KiCad 解析（`pcb_probe/kicad_pcb.py`）

* 支援 KiCad 5（`module`）、6 / 7（`fp_text reference`）、8 / 9（`property "Reference"`）與只寫網路名稱的新格式。
* 擷取：元件編號、值、封裝（lib id）、元件面、元件位置 / 角度、屬性（smd / through_hole / dnp / exclude_*）；
  焊盤編號、類型、形狀、尺寸、鑽孔、層、網路（編號 + 名稱）、pinfunction、局部座標、全域座標、絕對角；
  板框（Edge.Cuts 的 line / rect / arc（三點與 KiCad 5 圓心式）/ circle / poly，含封裝內板框）、板厚、aux axis / grid origin。
* **座標約定**（模組 docstring 有完整推導）：
  * KiCad：mm、x 右、y **下**；檔案的焊盤 `(at x y angle)` 是封裝未旋轉座標系的局部位置 + **絕對**角度。
    全域 = 封裝位置 + Rk(θ)·局部，`Rk(θ) = [[cos, sin], [−sin, cos]]`（KiCad RotatePoint）。
  * 反面封裝：檔案內的局部座標已是 KiCad 翻面後的值，公式不變（Q1 SOT-23 驗證）。
  * pcb 座標：x 右、y **上**，原點預設板框左下角（`board_lower_left`；也可 `aux_axis` / `grid` / `page` / 指定點）；
    角度不變（逆時針為正）。正面焊盤 z = 0、法線 +z；反面焊盤 z = −板厚、法線 −z。
* **可探測面**：銅層 + 該面阻焊開窗；NPTH 不可探測；THT 兩面皆可。篩選 `PadFilter`：refs / nets（萬用字元）、
  pad_types、side、require_net（排除無網路與 `unconnected-*`）、include_dnp；每個被排除的焊盤都有原因。
* **驗證方式**：`tools/kicad/make_demo_board.py` 用 **KiCad 7.0.11 pcbnew API** 產生演示板（含 KiCad 自己的 `Flip()`），
  並讀出 KiCad 算出的每個焊盤座標（`test/data/*_pcbnew_pads.json`）；解析器 37 個焊盤（含 KiCad 5 格式檔）
  與 KiCad 差 < 0.5 nm、角度完全一致。

演示板 `config/boards/pcb_demo.kicad_pcb`（100 × 80 × 1.6 mm，與第二階段場景同位置）：

| 元件 | 說明 | 用途 |
|---|---|---|
| FID1–FID3 | Ø1 mm 基準點（無網路） | 標定 |
| TP1–TP4 | Ø1.5 測試點（正面，= 第二階段 TP1–TP4） | 探測 |
| TP5 | Ø1.5 測試點（反面） | 反面探測 |
| R1 / R2 | 0603，0° / 90° | 旋轉驗證 |
| U1 | SOIC-8，45°，U1.5 無網路 | 任意角度、無網路排除、細間距 |
| Q1 / R3 | SOT-23（−30°）/ 0603，反面 | 翻面鏡射驗證 |
| C1 | Ø8 電解（THT），本體 = 場景 wc_c1 | 正面被元件擋住 → 拒絕；反面可達 |
| J1 | 1×4 排針（THT），本體 = 場景 wc_j1 | 反面探測 |
| H1 | M3 NPTH | 不可探測 |

![KiCad 解析視覺化](images/kicad_demo_pads.png)

## 4. 座標轉換鏈與標定（`pcb_probe/calibration.py`）

```
PCB 座標系 ──T_base_pcb──► 機械臂基座 base ──T_base_flange(q)──► 法蘭 link6 ──T_flange_tip──► 探針 TCP
（標定 / 手動）              （FK，MoveIt / 獨立 URDF）           （tools/*.yaml；樞軸標定）
world ──T_world_base_i──► base_i         （雙臂預留，單臂 = 單位矩陣）
```

* 針尖目標：測點 p、法線 n（pcb）→ base；工具 z 軸 = −n，繞軸 yaw 為冗餘自由度；
  停止點 = p + n·stop_offset（standoff：+間隙；contact：−超行程）；預接近點 = 停止點 + n·approach_distance。
  法蘭目標 = 針尖目標 · inv(T_flange_tip)（`FrameChain.flange_for_tip`）。
* 標定方法：`manual`（xyz + rpy）、`fiducial`（≥3 非共線點剛體最小平方，回報每點殘差 / RMS / 條件數，
  共線或殘差超限拒絕）、`planar`（水平板 2D，≥2 點）、`pivot`（TCP 樞軸標定，≥4 姿態）。
* 量測來源介面 `FiducialSource`：`ManualFiducials`（YAML）、`ProbeTouchFiducials`（觸碰時 FK，預留真機流程）、
  `VisionFiducials`（**預留，未實作**）。
* 場景使用標定結果：`pcb.pose: {calibration: calib/pcb_demo_fiducial.yaml}`。
  ⚠ 目前 `calib/pcb_demo_fiducial.yaml` 由 **合成量測**（名義位姿 + 0.4 mm / 0.3° 偏差 + 20 µm 雜訊）擬合，檔案標 `synthetic: true`。

## 5. 探針工具模型

### 5.1 工具設定（單一來源）`config/tools/probe_v1_assumed.yaml`

| 參數 | 值 | 狀態 |
|---|---|---|
| 法蘭面 → 針尖（TCP） | 120 mm | **工程假設**（使用者指定） |
| 探針長度 | 100 mm（z 20 → 120 mm） | **工程假設** |
| 探針主體直徑 | 10 mm（z 20 → 112 mm） | **工程假設** |
| 針管 | Ø2 × 5 mm（z 112 → 117） | 假設（未選型號） |
| 彈簧針頭 compliant_tip | Ø1 × 3 mm，行程 1.5 mm | 假設（未選型號） |
| 法蘭支架 0–20 mm | R29.5 / R26 / R11（CAD v0.1 flange 版包絡） | 設計值（mechanical/） |
| 安裝方向 | 工具軸 = link6 +z，無偏移 | 假設（需樞軸標定） |

運動控制程式不含任何探針尺寸；換探針只改這個 YAML。

### 5.2 URDF / Xacro（`src/pcb_probe/urdf/`）

* `probe_tool.xacro`：巨集 `pcb_probe_tool(parent, tool_file)`，以 `xacro.load_yaml` 讀**同一份**工具 YAML，
  產生 `probe_mount`、`probe_tool`（各圓柱段 visual + collision）、`probe_tip`（彈簧針頭）、`probe_tcp`（針尖）。
* `arm_with_probe.urdf.xacro`：官方 `agx_arm_description` 的 URDF（只讀）+ 探針；`launch/probe_tool_view.launch.py` 在 RViz 檢視。
* MoveIt 規劃仍用官方 demo：`tcp_offset`（TCP）+ 附著碰撞物件 `wc_probe_tool` / `wc_probe_tip`（同一份 YAML 產生）。
  `test/test_probe_urdf.py` 確認：URDF `probe_tcp` = link6 · T_flange_tip = 官方 MoveIt `tcp_link`（誤差 < 1e-12 m），
  collision 圓柱 = YAML 各段。

### 5.3 接觸模式的碰撞處理

* 探針分兩個附著物件：剛性本體 `wc_probe_tool`（支架 + 主體 + 針管）與彈簧針頭 `wc_probe_tip`。
* `approach.mode: contact` 時 ACM **只**放行 `wc_probe_tip ↔ wc_pcb`；針頭碰元件（例如 C1）、針管 / 主體碰板仍判碰撞
  （S2：針尖壓入 0.5 mm 有效、壓入 4 mm 時針管碰板被拒絕）。

## 6. 多焊盤探測序列（`probe_sequence`）

| 步驟 | 實作 |
|---|---|
| 1 讀焊盤 | 場景 `pcb.kicad` → `Scene.test_points`（名稱 REF.PAD）；序列設定 `points` 可再指定子集 |
| 2 座標轉換 | `T_base_pcb`（標定檔）、`T_flange_tip`（工具 YAML），launch 時以 `tcp_offset` 把 `tcp_link` 放到針尖並以 FK 核對 |
| 3 目標姿態 | 工具 z = −法線；yaw 候選依關節距離排序，選第一個全部檢查通過的解 |
| 4 安全高度 | 預接近點 = 焊盤外 `approach_distance`（25 mm，> 最高元件 11 mm）；轉移 Pilz PTP（失敗改 OMPL），逐點 + 0.02 rad 內插碰撞檢查 |
| 5 低速接近 | 直線（1 mm 取樣，碰撞檢查開啟）；針尖線速度 ≤ `max_tcp_speed`（10 mm/s）；直線度 / 姿態 / 關節跳變 / 終點驗證 |
| 6 接觸 + 量測 | contact 模式停在板面下 `contact_overtravel`（0.5 mm 彈簧壓縮）；settle 後 `ContactMonitor` 確認接觸 → `MeasurementInterface.measure()` |
| 7 抬升 / 下一點 | 回撤 = 接近軌跡逐點反向；下一點從本點預接近姿態轉移；全部完成後回序列起始姿態 |

* **排序**：`nearest_2opt`（pcb 平面）；演示板 17 點路徑 274.5 → 171.1 mm。
* **拒絕處理**：`on_refuse: skip`（記錄原因碼與接觸物件、跳過）或 `abort`；執行失敗 / 未確認接觸 → 中止序列。
* **直線路徑兩種模式**（`approach.cartesian_mode: auto`）：
  * `server`：新版 moveit_msgs（Mac 容器）由 `compute_cartesian_path` 以速度比例參數化，客戶端再強制 TCP 線速度上限；
  * `chunked`：舊版 moveit_msgs（雲端 2.2.1 沒有速度比例欄位，伺服器全速參數化後 TOTG 只剩約 5 點 → 關節跳變超限）
    → 1 mm 分段呼叫 `compute_cartesian_path`（碰撞檢查開啟）取得密集路徑，客戶端梯形時間律（`trajectory.py`）。
* **報告**：`log/probe/seq_*.json`（每點：pcb / base 座標、規劃指標、執行分段、接觸、量測）、`.csv`、`.svg`。

### 執行模式與安全聯鎖（`safety.py`）

| 模式 | 行為 |
|---|---|
| `dry_run`（**預設**） | 只規劃與驗證，不送任何軌跡；下一點從上一點預接近姿態串接規劃 |
| `sim` | 先查 `/controller_manager/list_hardware_components`：**全部**是 `mock_components/GenericSystem` 才送軌跡；查不到或有其他外掛 → 拒絕（exit 4） |
| `hardware` | **本階段一律拒絕**（exit 4）。日後放行至少需要：`safety.allow_hardware`、環境變數確認字串、非模擬接觸監測（力 / 電流 / 柔順開關）與力上限、完成標定與無 PCB 空跑 |

接觸監測介面 `ContactMonitor`：`SimulatedContactMonitor`（針尖 FK，壓縮超過行程視為異常）；
`ForceContactMonitor`、`CurrentContactMonitor`、`SwitchContactMonitor` 為預留（未實作）。

## 7. 量測介面（`measurement.py`）

* `MeasurementRequest`（point / net / kind / reference / probe_b / arm / contact）→ `MeasurementResult`
  （value / unit / status / verdict / expected / **simulated** / instrument）。
* `MockMeasurement`：`config/measurement/mock_demo.yaml` 的網路模型（對 GND 電壓、容差、電阻），固定種子雜訊，
  可注入 `open` / `short` 故障；接觸未確認時不量測（`skipped`）。
* 預留：`ScpiDmmMeasurement`（SCPI 萬用表，pyvisa）、`AdcMeasurement`；呼叫即 `NotImplementedError`。
* 單臂限制：電壓 / 電阻需要第二接點 → 目前假設夾具接地彈片接 `reference_net`（GND）；雙臂時 `probe_b` 為另一支探針。
* 每筆結果另發布到 `/pcb_probe/measurements`（`std_msgs/String`，JSON）。

## 8. 雙臂預留

* 序列設定 `arms: [{id, robot, base_in_world, zone_x}]`；`ordering.assign_arms` 依區域 / 距離分配焊盤；
  `MeasurementRequest.arm / probe_b`；`FrameChain.t_world_base`。
* **未實作**：兩臂同時規劃與避碰（需合併 URDF / SRDF 或雙 move_group 協調）、時間同步、雙探針兩點量測。

## 9. 驗收（`tests/sim/verify_sequence.py`，S1–S8）

| 測試 | 內容 |
|---|---|
| S1 | KiCad 場景 + 標定位姿；TCP = 120 mm 針尖；探針本體與針頭都附著；ACM 只放行針頭↔PCB；KiCad TP1–TP4 = 第二階段測點 |
| S2 | 接觸姿態（壓入 0.5 mm）有效；壓入 4 mm（針管碰板）判碰撞 `wc_probe_tool↔wc_pcb` |
| S3 | 安全聯鎖：mock → sim 放行；注入非模擬外掛 → 拒絕；hardware 模式拒絕且未送軌跡 |
| S4 | dry-run 17 點：15 點通過、C1.1 / C1.2 被拒絕（接觸 wc_c1）、未送軌跡、手臂未動 |
| S5 | sim 5 點（含 C1.1）：4 點接近 → 接觸（壓縮 0.5 mm）→ 模擬量測 pass → 回撤；C1.1 跳過；TCP 速度 ≤ 上限；回撤 = 接近反向；回起點 |
| S6 | 反面場景 dry-run 12 點全部通過，工具軸 = base −z，C1 THT 焊盤從反面可達 |
| S7 | `on_refuse: abort`：第一點被拒絕即停止、未送軌跡 |
| S8 | 量測故障注入（SIG_A 開路）→ verdict fail 被記錄，序列繼續 |

另有單元測試（不需 ROS）：`test_kicad_pcb.py`、`test_calibration.py`、`test_sequence_logic.py`；
需 ROS 的 `test_probe_urdf.py`（xacro 一致性）。

## 10. 需要實物確認的參數（第三階段新增）

| 參數 | 位置 | 目前值 | 確認方式 |
|---|---|---|---|
| 探針型號、長度、直徑、針管 / 針頭尺寸 | `tools/probe_v1_assumed.yaml` | 100 mm / Ø10 / Ø2 / Ø1（假設） | 選型後依規格書更新；URDF 自動跟隨 |
| 法蘭 → 針尖（TCP）與偏擺 | 同上 `tip_xyz_rpy` | [0, 0, 0.120]（假設） | `pivot_calibration`（≥4 姿態觸碰同一點）|
| 彈簧行程、接觸壓縮量、接觸力 | `compliant_tip.travel`、`task/multi_pad.yaml contact_overtravel` | 1.5 mm / 0.5 mm（假設） | 規格書力–行程曲線、焊盤可承受力 |
| T_base_pcb | `calib/pcb_demo_fiducial.yaml` | **合成資料** | 真機觸碰（ProbeTouchFiducials）或視覺量測基準點後重新擬合 |
| KiCad 原點與板框 | `scenes/*.yaml pcb.kicad.origin` | 板框左下角 | 與夾具定位基準一致 |
| 元件高度 / 本體碰撞模型 | `scenes/*.yaml components` | 手動演示值（C1 11 mm、J1 9 mm、U1 1.75 mm） | 依 BOM / 3D 模型；之後可自動由 KiCad 3D 模型高度產生 |
| 安全高度、接近速度 | `task/multi_pad.yaml` | 25 mm、10 mm/s | 依最高元件與探針 / 焊盤損傷風險 |
| 量測期望值 | `measurement/mock_demo.yaml` | 演示值 | 依電路設計與測試規範 |
| 量測儀器、接地參考接點 | `measurement.py` 預留後端 | 未選定 | 選型後實作 `MeasurementInterface` |

## 11. 已知限制

* mock 硬體指令即狀態：到位誤差 ~1e-7 m 只反映 IK / FK 數值收斂，不代表真機精度與跟隨誤差。
* 接觸是「幾何虛擬接觸」：mock 控制器不會因接觸停止；真機需力 / 開關回授的 guarded move（介面已預留）。
* 元件碰撞模型仍需手動填寫（`components`）；KiCad 板檔只提供焊盤與板框，沒有元件高度。
* 細間距焊盤（U1 SOIC 1.27 mm）在 Ø1 mm 針頭下可行，但更小間距（0.5 mm QFN 等）需要更細的針頭與更準的標定。
* 序列中各點獨立規劃（不做全域時間最佳化）；排序只看 pcb 平面距離。
