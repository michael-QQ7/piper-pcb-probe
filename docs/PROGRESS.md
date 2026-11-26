# 開發進度

## 第三階段：KiCad 焊盤 → 自動探針定位與多焊盤探測序列（2026-11-26，Claude Code Cloud，虛擬 / dry-run）

分支 `feature/pcb-probe-motion`（同步 `claude/piper-pcb-probe-motion-0ru2oz`），不動 `main`。設計見 [KICAD_SEQUENCE.md](KICAD_SEQUENCE.md)。
全部在雲端以 **虛擬驗證** 完成：mock 硬體、Mock 量測、合成標定資料；**沒有任何真機、CAN、硬體量測**。

### 已完成

| 項目 | 內容 |
|---|---|
| A KiCad 解析 | `kicad_pcb.py`：KiCad 5–9 板檔 → 元件 / 焊盤 / 網路 / 正反面 / 板框 / 板厚；封裝局部 → 全域 → pcb 座標（y 翻轉、原點可選）；可探測面、篩選（萬用字元、排除原因）；JSON / CSV / SVG（`kicad_pads`）。以 KiCad 7.0.11 pcbnew API 產生演示板並逐焊盤比對 |
| B 座標鏈與標定 | `calibration.py`：PCB → Base → Flange → TCP（`FrameChain`，world→base 雙臂預留）；基準點剛體擬合（殘差 / 條件數 / 共線與錯配拒絕）、平面、手動、TCP 樞軸標定；量測來源介面（人工 / 觸碰 / 視覺預留）；`pcb_calibrate`；場景 `pcb.pose.calibration` |
| C 探針模型 | `tools/probe_v1_assumed.yaml`（使用者工程假設：100 mm、Ø10、法蘭→針尖 120 mm；0–20 mm 沿用 CAD v0.1 支架包絡；彈簧針頭 compliant_tip）；`urdf/probe_tool.xacro`（讀同一份 YAML）+ `arm_with_probe.urdf.xacro` + `probe_tool_view.launch.py`；離線可達性 `probe_reach`（官方 URDF + DLS IK） |
| D 運動控制 | `probe_sequence` 節點：KiCad 焊盤 → 標定 → 排序（最近鄰 + 2-opt）→ 每點：安全高度（Pilz PTP / OMPL）→ 沿法線 ≤10 mm/s 直線接近 → 接觸（彈簧針壓縮 0.5 mm，ACM 只放行針頭↔PCB）→ 量測 → 原路回撤 → 下一點 → 回起點；預設 dry-run；sim 需 ros2_control 全為 mock；hardware 一律拒絕（exit 4） |
| E 量測介面 | `MeasurementInterface`、`MockMeasurement`（網路模型、固定種子、開路 / 短路注入，結果 `simulated: true`）、SCPI / ADC 預留；`/pcb_probe/measurements`；接觸監測介面（虛擬 / 力 / 電流 / 開關預留） |
| 雙臂預留 | 序列 `arms`、`assign_arms`、`MeasurementRequest.arm / probe_b`、`FrameChain.t_world_base`（未實作協同） |
| 舊版 MoveIt 相容 | moveit_msgs 2.2.1（無 Cartesian 速度比例）：任務自動改 chunked 直線路徑（1 mm 分段 + 客戶端梯形時間律）；第一階段 T9 客戶端等比放慢 |
| 雲端環境 | `cloud_setup.sh` 修正 vcstool（setuptools<81）；新增 `cloud_docker.sh`（Docker Hub MoveIt 2 映像、`--network none` 容器） |
| 腳本 / 驗收 | `sequence_demo.sh`；`probe_test.sh` 新增 S1–S8；`tests/sim/verify_sequence.py` |

### 實際測試結果（雲端虛擬驗證）

環境：Claude Code Cloud（Ubuntu 24.04 x86_64）+ `moveit/moveit2:humble-release`（Ubuntu 22.04、Humble、MoveIt 2.5.9、
ros2_control 2.54.0、moveit_msgs 2.2.1，amd64）容器 `--network none`。`colcon build` 5/5 套件成功。

最終驗收：容器內 `./scripts/probe_test.sh`（exit 0）

| 階段 | 結果 | 報告（雲端 log/，不入庫） |
|---|---|---|
| 單元測試（容器 Python 3.10：幾何、設定、KiCad、標定、序列邏輯、xacro 一致性） | 51/51 | `log/test/probe_unit_20261126-121120.xml` |
| 第二階段 P1–P7（probe_demo，110 mm） | 7/7，16.8 s | `log/test/probe_verify_20261126-121120.json` |
| 第三階段 S1–S8（probe_v1_assumed，120 mm） | 8/8，58.7 s | `log/test/seq_verify_20261126-121120.json` |
| 第一階段 T1–T9 | 9/9，39.8 s | `log/test/sim_verify_20261126-121307.json` |

另：雲端宿主機 venv（Python 3.13、無 ROS）單元測試 46 passed、1 skipped（xacro 一致性測試需 ROS）。

| 測試 | 關鍵數據 |
|---|---|
| KiCad vs pcbnew | 37 個焊盤（演示板 32 + KiCad 5 格式 5）位置差 ≤ 4.9e-7 mm、角度差 0；板框與 pcbnew 外接矩形差 = 線寬一半 |
| S1 | 17 個焊盤（KiCad 篩選：TP*、R1、R2、U1、C1；排除 U1.5 無網路、TP5 反面…）；標定位姿（合成）；法蘭→tcp_link = 0.120 m；KiCad TP1–TP4 = 第二階段測點；直線模式 chunked |
| S2 | 針尖壓入 0.5 mm 有效（無接觸）；壓入 4 mm → `wc_probe_tool↔wc_pcb` 碰撞 |
| S3 | `list_hardware_components` = `FakeSystem / mock_components/GenericSystem` → sim 放行；注入非模擬外掛 → `HARDWARE_NOT_ALLOWED`；hardware 模式拒絕、送出 0 條軌跡 |
| S4 dry-run | 15 規劃通過、C1.1 / C1.2 `APPROACH_BLOCKED`（`wc_c1↔wc_probe_tip`）；0 條軌跡；排序路徑 274.5 → 171.1 mm；直線偏差 ≤ 0.49 µm |
| S5 sim | TP1.1 / TP2.1 / R2.1 / U1.1：壓縮 0.500 mm、橫向 ≤ 0.1 µm、軸線 ≤ 5e-7 rad；針尖峰值 10.0 mm/s（上限 10）；回撤 = 接近反向；Mock 量測 3.3016 / −0.0026 / 1.6507 / 3.3007 V 全 pass（simulated）；C1.1 跳過；13 條軌跡；回起點關節誤差 2e-16 rad |
| S6 反面 | 12 個反面焊盤（TP5、Q1、R3、C1、J1）全部規劃通過，工具軸 = base −z；C1 THT 從反面可達 |
| S7 / S8 | abort 時第一點被拒絕即停止（0 軌跡）；SIG_A 開路注入 → fail 記錄、序列繼續 |
| 完整序列（開發期） | `probe_sequence --mode sim` 17 點：15 pass、2 refused、46 條軌跡、109 s |
| 離線可達性 | `probe_reach`：17/17 運動學可達（關節裕度 ≥ 0.54 rad、σmin ≥ 0.17）；far_board 不可達 |
| RViz | 雲端 Xvfb + 容器 RViz 擷取 `docs/images/rviz_seq_*.jpg`（sim 6 點）；`probe_tool_view.launch.py` TF `link6→probe_tcp = (0, 0, 0.120)` |

### 尚未驗證

* **Mac 容器（arm64、MoveIt 2.5.10、新版 moveit_msgs）**：第三階段未在 Mac 跑過；新版走 `server` 直線模式（伺服器速度比例 + 客戶端 TCP 速度上限），雲端只測了 `chunked`。
  需在 Mac 執行 `./scripts/build.sh && ./scripts/probe_test.sh`。
* noVNC 中的 RViz 互動（雲端只有 Xvfb 截圖）；`joint_state_publisher_gui`（雲端映像沒有）。
* 任何真機：探針實際尺寸、TCP、PCB 位姿（標定檔為合成資料）、接觸力、彈簧壓縮、控制器跟隨誤差、量測儀器。
* `mechanical/`（`--mech`）在雲端未執行；AIRBOT Play 仍未實測。

### 已知問題 / 限制

1. 雲端映像比 Mac 舊（MoveIt 2.5.9 / moveit_msgs 2.2.1），雲端結果不等同 Mac 驗收。
2. 接觸是幾何虛擬接觸；mock 控制器不會因接觸停止，真機需 guarded move（力 / 開關回授，介面已預留）。
3. 元件碰撞模型仍手動填寫（KiCad 板檔沒有元件高度）。
4. 量測全部 Mock；單臂第二接點假設為夾具接地。
5. `docker run --network host` 與下載 micromamba 執行檔在雲端被權限分類器擋下（改用 `--network none` 容器）。

### 環境變更紀錄（雲端，session 結束即消失）

* 啟動雲端已安裝的 dockerd；拉 `moveit/moveit2:humble-release`；建立容器 `piper_cloud`、`piper_cloud_gui`（`--network none`）。
* 宿主機 apt 安裝 `kicad`（7.0.11，產生演示板）、`xvfb`、`imagemagick`、`xdotool`（RViz 截圖）。
* 未修改 `compose.yaml`、`docker/Dockerfile`、`piper.repos`；未推送 `main`。

### 下一步

見文末「下一階段建議（第四階段）」。

## GitHub 私有倉庫同步準備（2026-11-26，Windows 副本）

詳見 `docs/CLOUD_SYNC.md`。
* 盤點：專案 1.4 GB，其中 `mechanical/.venv` 905 MB、`src/agx_arm_ros` 339 MB、`third_party` 93 MB 均不入庫；Git 入庫 109 檔約 6 MB，無 ≥100 MiB 檔案（最大 0.7 MB），不需 LFS、不改寫歷史。
* 敏感資訊：全部歷史樣式掃描無命中。
* 新增：`.gitattributes`（`*.sh` / `*.py` 固定 LF）、`third_party.repos`（AIRBOT 釘選 commit）、`scripts/cloud_setup.sh`（雲端恢復）、`.claude/settings.json`（僅雲端觸發的 SessionStart hook）；`.gitignore` 補 `.venv/`、壓縮包、`.env` 等。
* Windows 副本 `core.filemode=false`：先前 9 個 `scripts/*.sh` 顯示 modified 只是權限位差異。
* 實測：`bash -n scripts/cloud_setup.sh` 通過。**未實測**：`cloud_setup.sh` 在 Claude Code Cloud 上的 `--lite` / `--ros` / `--mech`；雲端環境尚未實測。
* 上傳：2026-11-26 經使用者授權 push 到私有倉庫 `michael-QQ7/piper-pcb-probe`（visibility 確認 PRIVATE），遠端 `main` 與本機 `e4b6cfc` 一致、114 個檔案。

## 末端執行器機械設計 v0.1（2026-11-26，CAD 與幾何驗證）

使用者暫停第二階段 ROS 開發，改做 PiPER X 末端執行器（PCB 探針）機械設計。設計細節見 [END_EFFECTOR.md](END_EFFECTOR.md)。
本次在 Windows 副本（`E:\电赛\piper_ws`，Git Bash / PowerShell，**無 Docker**）完成，只新增 `mechanical/` 與文件，**未修改任何第一、二階段程式、設定或測試**。

### 已完成

| 項目 | 內容 |
|---|---|
| 官方資料 | 下載 PiPER X 中／英文手冊、PiPER 標準版手冊（AgileX 官網），網址與 SHA-256 記在 `mechanical/vendor/agilex/SOURCES.md`；`fetch_vendor.py` 可重下並核對。**官方沒有公開 STEP**（兩個官網下載中心與 GitHub 都查過） |
| 介面整理 | `params/piperx_interface.yaml`：J6 輸出端（PCD27 6×M3↓5、PCD24.25 3×Ø4↓3）、殼體端面（Ø57、PCD50 6×M3、2×Ø3）、官方法蘭（Ø57×10.5、Ø40 杯孔、D 面、4 徑向 M3）。30 項手冊標註、22 項官方網格量得、3 項待確認 |
| 手冊問題 | PiPER X 手冊第 8 章圖題錯位一節（「8.4 法兰尺寸」實為末端安裝面、「8.5 夹爪尺寸图」實為法蘭圖） |
| CAD 環境 | 專案內 venv `mechanical/.venv`：CadQuery 2.5.2 / OCP 7.7.2，`requirements.txt` 鎖版本（Python 3.11.6） |
| 模型 | J6 介面參考件、官方法蘭（依手冊圖）、探針末端執行器 v0.1 兩版（flange：插官方法蘭；direct：直鎖 J6），共用 Ø12 探針桿 + 黃銅錐形針座，TCP = 法蘭面外 110 mm |
| 匯出 | `mechanical/export/`：組合件與單件 STEP（link6 座標、零件命名、固定時間戳）、STL、BOM、預覽圖、第二階段格式的候選碰撞模型（未安裝到 pcb_probe） |
| 夾爪 / 座標系（補充） | 官方夾爪網格背蓋止口與徑向孔印證法蘭；ROS J6 末端座標 = `link6`，`tcp_offset` 相對 link6；SDK 法蘭 = link6 沿 z +0.26 mm |
| 示意圖 | `mechanical/export/drawings/`：J6 介面、原裝法蘭、兩版探針支架剖面（PNG + SVG，尺寸依來源上色） |
| 調研 | 無官方開源轉接件 CAD；社群只有 STL（見 END_EFFECTOR.md §8） |
| 驗證 | `mechanical/validate.py`（見下） |

### 實際測試結果

`mechanical\.venv\Scripts\python.exe mechanical\validate.py` → exit 0，**33 PASS / 0 FAIL / 2 WARN**，6.1 s，
報告 `log/mechanical/validate_20261126-171642.json`。

| 類別 | 結果 |
|---|---|
| 介面 vs 官方資料（M1–M6） | 手冊相對角度差 0.010°；孔位 vs link6/link5 網格 ≤ 12.7 µm、孔徑差 ≤ 2 µm；法蘭模型 vs `flange.stl` 體積 +0.012%、表面 p95 36 µm；法蘭鋁質量 40.3 g vs URDF 0.04 kg |
| 夾爪 / 嚙合 / 座標系 | 夾爪徑向孔 z 6.98 vs 7.0、方位差 0.5°；嚙合 4.5 / 5.5 / 4.5 mm；URDF vs SDK 只差 z +0.26 mm（殘差 1e-7）；零位 link6 = (96.64, 0, 216.80) mm |
| 設計（兩版各一套） | 實體有效、零件兩兩共同體積 0、孔位同軸、止口間隙 20 µm / D 面 60 µm / 杯底 1.0 mm、direct 版螺絲吃入 4.5 < 5 mm、針尖 (0,0,110.0000)、繞 J6 全行程與 link5 最小間隙 0.78 / 1.72 mm、質量 109.8 / 53.1 g、STEP 重讀體積差 ≤ 1e-6 |
| WARN | 兩版都超出第二階段演示碰撞模型（法蘭 R28.5 > R22、軸套 R10 > R6、針座錐頭 R6 > R1），已產生候選碰撞模型 |

### 尚未驗證

* 任何實物：沒有加工、列印、試裝，也沒有量測真實法蘭與 J6 端面；`status: mesh` 的 22 項都需實物確認。
* 彈簧探針型號未定：針座孔徑、插座、伸出長度、行程都是佔位值（`status: pending`）。
* 候選碰撞模型未放進 `src/pcb_probe/config/tools/`，第二階段驗收（`probe_test.sh`）未用新模型重跑；本機無 Docker，也沒有重跑第一、二階段測試（本次未改 ROS 程式）。
* `mechanical/` 在 macOS 未實測（requirements 版本以 Windows x64 實測）。
* SolidWorks 實際開啟 STEP 未驗證（只以 OpenCascade 重讀驗證）。

### 已知問題

1. 官方未公開 STEP；介面依手冊圖重建，正式加工前建議向 AgileX 索取 STEP 比對。
2. 推算裝上官方法蘭限位螺栓後 J6 機械行程約 ±123°（由網格槽角推算，待確認），小於規格 ±165° 與 URDF ±170°。
3. 官方 URDF 的 `flange_joint` 使法蘭孔與 J6 孔差 26.88°（只影響 RViz 顯示）；link6 網格輸出面傾斜 0.32°（110 mm 處約 0.6 mm，需 TCP 標定）。
4. 本副本的 `scripts/*.sh` 在 Windows 上失去執行權限位（git 顯示 mode 100755 → 100644），屬檢出環境差異，未提交。

### 下一步

選定探針型號 → 更新參數重建；確認有無官方法蘭並量測待確認項；把候選工具檔放進 pcb_probe 在 Mac 容器重跑 `probe_test.sh`；
確認 J6 機械限位並評估收窄 MoveIt joint6；STL 打樣試裝後再出金屬件圖。

## 第二階段：PCB 單測點探針任務（2026-11-26 完成，虛擬 mock）

範圍：PiPER X 單臂 mock 仿真；在 RViz 看到機械臂帶探針從測點上方沿板面法線直線接近、停在間隙、沿原路徑回撤，
並以腳本重現與驗收。不含雙臂、真實接觸 / 電阻量測、CAN、RDK。設計細節見 [PCB_PROBE.md](PCB_PROBE.md)。

### 交付命令

```bash
./scripts/probe_demo.sh      # 演示（預設 TP1，RViz：http://localhost:6080/vnc.html?autoconnect=1&resize=remote）
./scripts/probe_test.sh      # 驗收：pytest + P1–P7 + 第一階段 T1–T9（需無演示執行，約 2 分鐘）
```

### 已完成

| 項目 | 內容 |
|---|---|
| 自建套件 `src/pcb_probe` | ament_python：`geometry`（純數學）、`config`（YAML 驗證）、`scene`（規劃場景 / RViz 標記）、`moveit_io`（move_group 標準介面）、`task`（規劃 → 驗證 → 執行或拒絕）、`cli`（`ros2 run pcb_probe probe_task`）、`launch/probe_sim.launch.py` |
| 碰撞模型（演示值） | 工作台 1.2 × 0.9 m、PCB 100 × 80 × 1.6 mm、夾具底板 + 兩條壓條、兩個高元件（C1 圓柱、J1 連接器）、探針（轉接座 Ø44×15 + 套筒 Ø12×70 + 針頭 Ø2×25 mm，以 AttachedCollisionObject 附著於 `link6`）；ACM 只放行「底座 ↔ 工作台」 |
| PCB 座標系 / 測點 | 原點在板左下角頂面，z = 板面法線；TP1–TP4 與法線在 `scenes/pcb_demo.yaml` |
| TCP = 針尖 | 用官方 launch 參數 `tcp_offset:=[0,0,0.110,0,0,0]` 把 `tcp_link` 放到針尖；任務啟動時以 FK 實測核對（殘差 1.2e-16 m） |
| 動作 | 起點 →（Pilz PTP，失敗改 OMPL）→ 預接近點（間隙 + 40 mm）→（Cartesian 直線，1 mm 步長，5 % 速度）→ 停在 2 mm 間隙 → 停留 → 接近軌跡逐點反向回撤 → 轉移軌跡反向回起點 |
| 安全拒絕 | 先規劃並驗證全部軌跡才執行；12 種原因碼（不可達、預接近碰撞、直線被擋 + 接觸物件、直線不完整、偏離直線、轉移失敗、TCP 不符、場景缺件、板外測點…），拒絕時不送出任何軌跡 |
| 機型分離 | 機型專屬內容只在 `config/robots/*.yaml`（規劃群組、ik / 法蘭 link、控制器、joint_states、launch 套件與參數、TCP 方式）；新增 `piper`、`piper_l`、`piper_h`（實測）、`airbot_play`（只寫設定） |
| 腳本 | `scripts/probe_demo.sh`、`scripts/probe_test.sh`；`sim.sh` 加 `--probe`；`_common.sh` 轉發 `ARM_TYPE` 等環境變數到容器、新增 `wait_sim_ready` |
| 候選機型核對 | [ROBOT_MODELS.md](ROBOT_MODELS.md)：PiPER 系列 4 型號本機實測、AIRBOT Play 文件 / 原始碼確認與缺項 |
| 第一階段 T1 修正 | `verify_single_arm.py` 的 T1 原本只等節點出現就查一次控制器，若 spawner 尚未完成會得到空清單（第二階段第一次正式驗收實際遇到 `controllers: {}`）。改為在 `--wait` 期限內輪詢到兩個控制器皆 active。判定條件不變 |

### 實際測試結果（虛擬，PiPER X）

正式驗收：`./scripts/probe_test.sh`（exit 0）

| 階段 | 結果 | 報告 / 日誌 |
|---|---|---|
| 單元測試（幾何、設定檔、5 份機型設定） | 14/14 通過 | `log/test/probe_unit_20261126-131704.xml` |
| 探針任務驗收 P1–P7 | 7/7 通過，9.5 s | `log/test/probe_verify_20261126-131704.json`、工作站日誌 `log/test/probe_sim_20261126-131704.log` |
| 第一階段回歸 T1–T9（預設設定，無探針） | 9/9 通過，37.0 s | `log/test/sim_verify_20261126-131728.json` |

| 測試 | 結果 | 關鍵數據 |
|---|---|---|
| P1 場景與 TCP | PASS | 7 個世界物件 + 探針附著 `link6`；底座↔工作台允許接觸；法蘭→`tcp_link` = (0, 0, 0.110) m；獨立 URDF FK 與 MoveIt FK 差 2.8e-16 m |
| P2 碰撞檢查有效 | PASS | 針尖插入板內 3 mm 的狀態被判碰撞（`wc_probe_tool`↔`wc_pcb`、↔`wc_fixture_plate`）；帶碰撞檢查的 IK 對該位姿無解；預接近狀態有效 |
| P3 正常測點 TP1 | PASS | yaw 45°、轉移 Pilz PTP（2.02 s）、直線 17 點（1.59 s）；停止時針尖距板面 2.0005 mm（FK 與 TF 一致）、橫向誤差 1.8 µm、軸線誤差 1.1e-8 rad；針尖偏離直線（含內插）9.3 µm；回撤軌跡 = 接近軌跡逐點反向；送出 4 條軌跡，回到起點關節誤差 0 |
| P4 TP2–TP4 | PASS | 全部規劃與驗證通過（只規劃不執行），直線偏差 9.6–9.9 µm |
| P5 障礙物擋住 | PASS | `APPROACH_BLOCKED`，fraction 0.585，接觸 `wc_obstacle_bridge`↔`wc_probe_tool`；送出 0 條軌跡、關節變化 0 |
| P6 不可達 | PASS | `TARGET_UNREACHABLE`：8 個 yaw 的停止位姿 IK 皆無解，針尖目標距底座 0.800 m；送出 0 條軌跡、關節變化 0 |
| P7 板外測點 | PASS | `CONFIG_INVALID`：TP_OFF (130, 40) mm 不在 [0,100]×[0,80] mm |

其他實測：

* **演示命令**（最終程式碼）：`./scripts/probe_demo.sh` 冷啟動（含 RViz）→ TP1 完成，針尖 2.001 mm，exit 0
  （`log/probe/demo_20261126-131958_TP1_nominal.json`）；`--variant blocked` → exit 2、`APPROACH_BLOCKED`
  （`demo_20261126-132010_TP1_blocked.json`）；`--variant far_board` → exit 2、`TARGET_UNREACHABLE`
  （`demo_20261126-132013_TP1_far_board.json`）；`--point TP3` → exit 0（`demo_20261126-132017_TP3_nominal.json`）。
  開發期另以 `--point TP2/TP4` 執行完成。
  RViz 截圖：`docs/images/rviz_probe_tp1_transfer.png`、`rviz_probe_tp1_stop.png`、`rviz_probe_tp1_blocked.png`
  （容器內 PIL 抓 Xvnc :1，1600×900 裁切 3D 視窗）。
* **其他 PiPER 型號 smoke test**：PiPER、PiPER L、PiPER H 各 7/7，見下方「機型 smoke test」。
* T4 KDL IK 往返本次成功率 96.7 %（29/30，門檻 90 %）；第一階段為 100 %，差異來自 KDL 隨機重啟，非回歸。

### 尚未驗證

* 任何真機行為：探針實際長度與偏擺、PCB 實際位置、控制器跟隨誤差、接觸力；mock 硬體執行誤差恆為 0。
* 真實接觸（彈簧探針壓縮）、電阻量測、雙臂、CAN、RDK。
* AIRBOT Play 的 mock 啟動與 smoke test（只讀原始碼並寫好 `robots/airbot_play.yaml`，未編譯、未執行，見 ROBOT_MODELS.md 第 3 節）。
* 傾斜 PCB / 非 +z 法線的整合測試（幾何有單元測試，未在 MoveIt 中跑過）。
* `piper_ros` 舊版驅動與其 MoveIt 設定（只核對目錄結構）。

### 已知問題與限制

1. 所有尺寸與位姿都是演示值；需實物標定的參數清單見 [PCB_PROBE.md 第 5 節](PCB_PROBE.md)。
2. `compute_cartesian_path` 的輸出已被時間參數化重新取樣（40 mm 約 17 點），直線度以相鄰點關節線性內插檢查；
   控制器實際用樣條插補，兩者有差異（目前量到 < 10 µm）。
3. 轉移段優先用 Pilz PTP（確定性）；被擋時退回 OMPL，路徑不唯一。AIRBOT 設定沒有 Pilz，只能用 OMPL。
4. RViz 2 文字標記遇空白只顯示一個詞（實測），狀態文字用底線；`DELETEALL` 依 namespace 清除。
5. 規劃場景物件以 `wc_` 前綴辨識，`probe_task` 每次會清掉舊的 `wc_*` 物件再套用。
6. `probe_test.sh` 需要乾淨環境（不得有演示在跑），因為 TCP 與場景由它設定；T1–T9 一律在預設設定（無探針）下跑。
7. 在容器內編譯 / 執行外部下載的 AIRBOT 原始碼被本機權限分類器擋下，需使用者明確同意後再做。

### 環境變更紀錄

* 未修改 Dockerfile、compose.yaml、piper.repos；未重建鏡像；未刪除任何容器、鏡像、Volume。
* 第一階段留下的背景演示（RViz）已以 `sim.sh --stop` 停止；目前留著一個探針工作站演示（`probe_demo.sh` 啟動，可用 `./scripts/probe_demo.sh --stop` 停止）。
* `third_party/`（git 忽略）：淺層 clone DISCOVER-Robotics 的兩個 AIRBOT 倉庫，只閱讀，未編譯、未執行。
* `log/` 下的報告與日誌只在本機（git 忽略）。

### 機型 smoke test（P1–P7，headless）

同一個任務、工具（`probe_demo`）與場景，只換 `PROBE_ROBOT`（最終程式碼，2026-11-26 13:18）：

| 機型 | 結果 | TP1 yaw / 轉移 | 停止間隙 | 直線偏差 | 報告 |
|---|---|---|---|---|---|
| piper | 7/7 | 225° / Pilz PTP | 2.0005 mm | 9.2 µm | `log/test/probe_smoke_piper_20261126-131827.json` |
| piper_l | 7/7 | 180° / Pilz PTP | 2.0005 mm | 9.7 µm | `log/test/probe_smoke_piper_l_20261126-131827.json` |
| piper_h | 7/7 | 225° / Pilz PTP | 2.0005 mm | 9.2 µm | `log/test/probe_smoke_piper_h_20261126-131827.json` |
| airbot_play | 未執行 | — | — | — | 見 [ROBOT_MODELS.md](ROBOT_MODELS.md) 第 3 節 |

執行方式（容器內）：`PROBE_ROBOT=<機型> /ws/scripts/sim.sh --probe --detach --headless`，
再 `python3 /ws/tests/sim/verify_probe_task.py --robot <機型> --report …`，或直接 `PROBE_ROBOT=<機型> ./scripts/probe_test.sh --skip-base`。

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

### 第一階段當時的下一階段建議（已於第二階段完成第 1、2 項）

1. **PCB 工作站虛擬場景**：在 MoveIt planning scene 加入工作台、PCB 治具、探針工具的碰撞模型；以 `tcp_offset` 定義探針尖端 TCP。
2. **探針下壓運動原語**：基於 T9 的 Cartesian path 建立「接近 → 直線下壓 → 停留 → 抬起」的動作服務（自建套件，例如 `src/piper_pcb_motion`），並納入自動測試。
3. **雙臂虛擬模型**：評估以官方 xacro 組合兩台 PiPER X（左右 namespace 或單一 move_group 多群組），驗證雙臂避碰。
4. **真機前置（需批准後才執行）**：閱讀 `agx_arm_ctrl` 與 pyAgxArm 的使能、限速、急停流程，撰寫真機安全檢查清單；以 `follow:=true` + `auto_control_gate:=true` 作為第一次上機配置。
5. **RDK 移植**：在 RDK 上直接用 `docker/Dockerfile` 建置（移除 noVNC 部分），驗證 CAN 介面與即時性。

## 下一階段建議（第四階段）

1. **Mac 容器驗收**：`git pull` 後 `./scripts/build.sh && ./scripts/probe_test.sh`（新版 moveit_msgs 走 server 直線模式），
   `./scripts/sequence_demo.sh --mode sim` 在 noVNC 檢查 RViz。
2. **探針選型與實物參數**：選定彈簧探針 → 更新 `tools/probe_v1_assumed.yaml`（URDF 自動跟隨）與 `mechanical/params/probe_tool_v01.yaml`，
   重建 CAD、重跑 S1–S8；以 `pivot_calibration` 做 TCP 標定。
3. **真機前置（需使用者批准）**：無 PCB、低速空跑 TCP 驗證；觸碰基準點（`ProbeTouchFiducials`）取得真實 `T_base_pcb`；
   實作力 / 開關接觸監測與 guarded move，之後才評估放寬 `safety.py` 的 hardware 模式。
4. **量測後端**：選定萬用表 / ADC，實作 `MeasurementInterface`（`simulated=False`），接地參考與夾具設計。
5. **元件碰撞模型自動化**：由 KiCad 3D 模型 / 封裝高度屬性產生元件包絡，取代手動 `components`。
6. **雙臂**：合併兩台 PiPER X 的 URDF / SRDF 或雙 move_group 協調，`assign_arms` 分區、雙探針兩點量測（電阻 / 短路）。
7. AIRBOT Play mock smoke test（沿用第二階段建議，需使用者同意編譯外部原始碼）。

## 第二階段當時的下一階段建議（第三階段已完成第 2、3 項的虛擬部分，第 4 項完成演算法）

1. **AIRBOT Play mock smoke test**：使用者同意後，在 `third_party/airbot_ws` 獨立 overlay 編譯 `airbot_play_description`、
   `airbot_play_movit_config`，啟動 `demo.launch.py`（mock），執行 `PROBE_ROBOT=airbot_play ./scripts/probe_test.sh --skip-base`。
2. **接觸與量測前置**：把停止間隙改為「接觸 + 彈簧壓縮量」，對探針↔PCB 測點附近開放 ACM；加入力 / 電流閾值的虛擬量測介面（先 mock）。
3. **多測點序列**：從測點表（CSV / Gerber 匯出）讀入，最佳化順序，每點重用同一套驗證與拒絕邏輯。
4. **標定流程**：TCP 四點標定、PCB 三點觸碰或視覺 fiducial 標定，結果寫回 `tools/*.yaml`、`scenes/*.yaml`。
5. **雙臂**：工作站加入兩台底座位姿，評估單一 move_group 多群組 vs 兩個 namespace，驗證雙臂避碰。
6. **真機前置（需批准）**：沿用 `follow:=true` + `auto_control_gate:=true`，先在低速、無 PCB 的空間做 TCP 驗證。
