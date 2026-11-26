# 合成資料：KiCad 與程序化封裝渲染的可行性

> **所有合成資料都帶 `synthetic = true`，評估報告與真實資料分開；合成測試結果不得代替真實檢測精度。**

## 1. 兩條合成路線

| 路線 | 程式 | 產出 | 用途 | 已驗證 |
|---|---|---|---|---|
| A. 程序化封裝 ROI | `pcb_vision/synth/ic_pins.py` | 單顆 IC 的俯視 ROI（384²），8 種封裝（SOIC / SSOP / TSSOP / QFP / QFN / SOT / DIP / BGA），隨機 pitch、px/mm、旋轉、透視、阻焊色、HASL / ENIG、反光、模糊、雜訊；**解析式真值**（接觸點、腳尖、根部） | 驗證 OpenCV 精定位的像素誤差；YOLO-Pose 關鍵點管線可行性 | ✅ 800 張資料集 + 評估（TRAINING_REPORT.md §4） |
| B. KiCad `.kicad_pcb` → 2D 正射渲染 | `pcb_vision/synth/kicad_render.py` | 整板俯視影像、L1 / L3 標註、每個焊盤的 KiCad 名義座標（主工程 pcb 座標系，公尺）、**精確的 H_img_from_pcb** | 端到端驗證「ROI → 精定位 → 映射 → 修正估計」；未來 KiCad 引導 ROI / 標註初值 | ✅ 3 塊 KiCad 官方 demo 板解析，StickHub 修正驗證 |

## 2. KiCad 路線細節

* **不需安裝 KiCad**：自寫 S-expression 解析（KiCad 6–9 格式；實測 `version 20250907`）。讀取板框（Edge.Cuts）、封裝位置 / 角度 / 位號、
  焊盤（形狀 / 尺寸 / 層 / 鑽孔）、F.Cu 走線、F.SilkS 與 F.Fab 線段。
* **旋轉方向自動驗證**：比較兩種旋轉符號下「走線端點落在焊盤中心」的數量（StickHub：+1 → 119、−1 → 75），選一致者。
* **座標**：KiCad 板座標（mm、y 向下）→ 主工程 pcb 座標（原點 = 板框左下、y 向上、公尺），與 `src/pcb_probe/config/scenes/*.yaml` 一致。
* **類別**：由位號前綴推定（U / IC → ic、R → resistor、C → capacitor、J / P / CN / X → connector、TP → test_point、FID → fiducial）。
* 測試板來源：KiCad 官方原始碼鏡像 `KiCad/kicad-source-mirror` 的 `demos/`（commit `0658b9a`，GPL-3.0+ 專案內附檔案；
  只在本機下載到 `data/raw/kicad_demos/`，**不入庫**）。

### 端到端修正驗證（合成，StickHub，15 px/mm）

施加真值擺放誤差（繞板中心 0.6°、平移 (0.25, −0.15) mm），模糊 σ = 0.8 px、雜訊 σ = 3：

| 情境 | 名義目標 | 採用 | 全域修正誤差（板中心） | 角度誤差 | 採用點逐點誤差 中位 / p95 |
|---|---|---|---|---|---|
| 裸板（無元件本體） | 109 | 65 | **12.5 µm** | 0.010° | 25 / 44 µm（≈ 0.37 / 0.66 px） |
| 有元件本體，只用測點 / 連接器 | 39 | 8 | 36 µm | 0.197° | 35 / 80 µm |

報告：`reports/correction_synth_stickhub_{bare,populated}.json`。有本體時許多焊盤被遮住（`no_observation`）或質心偏移（被規則拒絕），
這正是真實場景會遇到的情形：**應優先用測試點、未遮蓋焊盤、fiducial 做全域修正**，引腳逐點修正只在通過品質檢查時採用。

## 3. 限制與領域差距

| 項目 | 現況 | 影響 |
|---|---|---|
| 材質 / 光照 | 平塗顏色 + 雜訊 + 高斯高光；無 BRDF、無鏡面反射方向性 | 真實錫面反光、陰影形狀差很多；**不能用合成精度推論真實精度** |
| 3D | 只有 2D 正射；無元件高度、無引腳彎折、無視差 | 真實相機有視差（calib.parallax_error_m）；需要 3D 渲染才可模擬 |
| 元件外觀 | 由 F.Fab 外框畫深色矩形；無絲印文字、無標記 | L1 偵測器用合成圖預訓練的效益有限 |
| KiCad 版本 | 只測 KiCad 9 檔；舊版 `module` / `fp_text` 已部分支援但未測 | — |

## 4. 擬真化的下一步（可行性評估）

1. **KiCad 3D → Blender**：`kicad-cli pcb export glb/vrml`（KiCad 7+）匯出含 3D 模型的板 → Blender（Cycles）隨機化光源 / 相機 / 材質 /
   景深 → 渲染 RGB + 實例遮罩 + 每個焊盤中心的 3D 點投影（精確真值）。需要在有 KiCad 與 Blender 的機器上做；本雲端環境沒有安裝，**未實測**。
2. **領域隨機化 + 少量真實資料微調**：合成資料只做預訓練，最終以真實資料微調、真實測試集驗收。
3. **Sim-to-real 檢查**：同一模型分別報告「合成測試集」與「真實測試集」；若兩者差距大，合成資料比例要降低。
