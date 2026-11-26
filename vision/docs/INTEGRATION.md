# 接入主工程的介面設計（本階段**只設計、不修改主工程**）

本模組（`vision/`）目前與主工程完全解耦：不 import ROS、不讀寫 `src/pcb_probe`、不改 `compose.yaml` / `docker/` / `piper.repos`。
以下是驗證通過後的接入方案，**每一步都需要使用者另行批准**。

## 1. 座標系與單位（與 docs/PCB_PROBE.md 一致）

| 座標系 | 定義 | 由誰提供 |
|---|---|---|
| `image` | 像素，左上原點，像素中心 = 整數座標 | 相機 |
| `pcb` | 板左下角、頂面；x 沿板長、y 沿板寬、z = 外法線；**公尺** | KiCad（名義）+ 本模組（觀測） |
| `base` | 機型 base_frame（PiPER X：base_link） | URDF |
| `camera_optical` | ROS 光學座標（z 向前） | 手眼 / 固定相機標定 |

影像 ↔ pcb 平面的單應：`H_img_from_pcb = K · [r1 r2 t]`（由 `T_camera_pcb` 與內參 K 求得），或用 ≥ 4 個 fiducial / 測點直接求
（`pcb_vision.calib.calibration_from_points`）。眼在手上時 `T_camera_pcb = (T_base_flange(q) · T_flange_camera)⁻¹ · T_base_pcb`。

## 2. 輸出介面：`pcb_vision.observation/0.1`（JSON）

定義在 `pcb_vision/interface.py`（dataclass + `json_schema()`），重點欄位：

```json
{
  "schema": "pcb_vision.observation/0.1",
  "image_id": "cam0_000123", "image_wh": [4096, 3000],
  "calibration": {"status": "calibrated", "H_img_from_pcb": [[...],[...],[...]], "rmse_px": 0.4, "m_per_px": 2.1e-5, "method": "fiducials"},
  "detections": [{"id": "d3", "level": "L1", "cls": "ic", "score": 0.91, "bbox_xyxy": [..], "package": "tssop",
                  "package_source": "heuristic", "accessible": "direct", "bbox_center_xy": [..]}],
  "contacts": [{"id": "d3.L5", "parent_id": "d3", "kind": "lead", "image_xy": [1834.27, 922.61], "image_std_px": 0.08,
                "source": "opencv_refine", "refine_ok": true, "accessible": "direct", "pcb_xy_m": [0.04512, 0.03301],
                "quality": {"side": "bottom", "pitch_cv": 0.03}, "usable_for_probe": true, "reasons": []}],
  "corrections": [{"target_id": "U3.12", "nominal_pcb_xy_m": [0.0450, 0.0330], "observed_pcb_xy_m": [0.04512, 0.03301],
                   "delta_m": [1.2e-4, 1e-5], "residual_after_global_m": 1.8e-5, "sigma_m": 1.7e-6,
                   "matched_candidate_id": "d3.L5", "status": "accepted", "reasons": []}],
  "global_correction": {"model": "rigid2d", "tx_m": 1.1e-4, "ty_m": 2e-5, "theta_rad": 0.0021, "scale": 1.0, "inliers": 37, "pairs": 40, "rmse_m": 2.3e-5},
  "models": {"l1": {"file": "l1l3_rf100_yolo11n_640.pt", "sha256": "..."}},
  "disclaimer": "experimental vision output; bbox centers are never probe contacts; ..."
}
```

硬性規則（`apply_contact_rules`）：框中心永不為接觸點；必須 refine / 關鍵點通過品質檢查；必須已標定；`none` / `unknown` 不可接觸、
`partial`（QFN 側焊盤）預設不可接觸；σ（公尺）> 50 µm 不可用。`usable_for_probe = true` 只代表「修正候選」。

## 3. 建議的 ROS 2 包裝（未來新套件 `src/pcb_vision_ros/`，不改 `pcb_probe`）

| 介面 | 類型 | 內容 |
|---|---|---|
| 訂閱 `/camera/image_raw`、`/camera/camera_info` | `sensor_msgs/Image`、`CameraInfo` | 影像與內參 |
| TF `base_link → camera_optical` | tf2 | 手眼標定結果（眼在手上：`link6 → camera_optical`） |
| 服務 `/pcb_vision/locate_targets` | 第一版：`std_srvs/Trigger`＋參數指定 scene / KiCad；第二版：自訂 `pcb_vision_msgs/srv/LocateTargets`（request：target ids、名義 pcb 座標、`T_base_pcb`；response：`TargetCorrection[]`、全域修正、JSON） | 拍照 → 推理 → 修正 |
| 發布 `/pcb_vision/observation` | `std_msgs/String`（JSON，schema 0.1） | 完整觀測，供記錄 / 除錯 |
| 發布 `/pcb_vision/markers` | `visualization_msgs/MarkerArray`（transient local） | 觀測點、修正向量（文字用底線，RViz 空白截斷問題） |
| 參數 | `weights_l1`、`tile`、`conf`、`max_sigma_m`、`max_correction_m`、`allow_partial` | |

推理後端：Mac 容器 / x86 用 onnxruntime 或 PyTorch；RDK 用 `hbm_runtime` 載入 `.bin`（MODEL_SELECTION.md §4）。
依主工程規則 6，新增套件不得與其他代理同時修改 `compose.yaml` / `docker/Dockerfile`；Python 依賴寫進 `docker/requirements.txt` 並鎖版本。

## 4. pcb_probe 如何使用（未來，需批准後才改）

```
probe_task（規劃前，可選步驟 vision_correction: true）
  ├─ 呼叫 /pcb_vision/locate_targets（名義測點 = scenes/*.yaml 或 KiCad）
  ├─ 全域修正：inliers ≥ 4 且 rmse < 30 µm 且 |t| < max_correction_m（建議 2 mm）、|θ| < 2°
  │     → T_base_pcb ← T_base_pcb · T_pcb(tx, ty, θ)（只改板面內 x / y / yaw；z 與法線不變）
  ├─ 逐點：status == accepted 的目標用觀測 xy；其餘用（修正後的）名義值
  ├─ 超出界限 / 標定失效 → 拒絕（新原因碼 VISION_CORRECTION_REJECTED），不送軌跡
  └─ 其餘流程不變：hover → 直線接近 → 2 mm 間隙 → 回撤；碰撞檢查照舊（視覺不能繞過 MoveIt 檢查）
```

`task.py` 仍不得出現機型名稱（主工程規則 10）；視覺修正只改 pcb 座標，與機型無關。

## 5. 接入前的驗收條件

| # | 驗收 | 門檻（建議） | 目前狀態 |
|---|---|---|---|
| V1 | 自建**真實**測試集（依 board_id 分組、未見過的板型）上的 L1 指標 | IC / 測點 AP50 ≥ 0.9；tiny 箱召回另列 | ❌ 尚無真實自建資料 |
| V2 | 真實影像 L3 接觸點誤差（對照 KiCad 名義 + 探針三點觸碰標定的板位姿，或高解析參考相機） | p95 ≤ 0.1 × pitch（0.5 mm pitch → 50 µm） | ❌ 只有合成結果（橫向 p95 < 0.015 mm，合成） |
| V3 | 單應標定重投影 | RMSE ≤ 0.5 px | 程式完成、合成驗證；未實拍 |
| V4 | Mac 容器虛擬整合：錄好的影像 → 服務 → `probe_task --plan-only`，修正正確套用、P1–P7 / T1–T9 不退化 | 全過 | ❌ 未做（本階段不改主工程） |
| V5 | RDK 板端：`.bin` 延遲、INT8 tiny / small 箱 AP 下降 | ≤ 5 % | ❌ 未做 |
| V6 | 失效模式：未標定、BGA、反光、遮擋、無目標時都必須拒絕而非輸出 | 100 % 拒絕 | 單元測試覆蓋規則；BGA 合成 0 / 80 誤判 ok |

## 6. 時間預算（估計，未實測）

整板 4096×3000、640 切片、25 % 重疊 ≈ 48 片：X5 BPU YOLO11n 8.2 ms × 48 ≈ 0.4 s（雙執行緒約 0.25 s）＋ 前後處理；
L3 精定位每顆 IC 約 5–20 ms（本機 CPU，合成 384² ROI）。探針任務是逐點、非即時，秒級可接受。
