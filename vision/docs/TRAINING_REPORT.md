# 初步訓練與驗證報告（2026-11-26，Claude Code Cloud，CPU）

> 範圍：資料集建置、兩次初步訓練、自動化評估、強健性、合成驗證、實拍定性檢查。
> **全部是離線 / 虛擬驗證**：沒有真機、沒有 RDK 板端、沒有自建真實測試集。合成資料的結果標記「合成」，不代表真實精度。

## 1. 訓練環境（`reports/env_check.json`）

| 項目 | 結果 |
|---|---|
| NVIDIA GPU / CUDA 裝置 | **無**（`nvidia-smi` 不存在；`torch.cuda.is_available() = False`） |
| PyTorch | 2.15.0（PyPI CUDA 13.2 建置，只能用 CPU） |
| Ultralytics | 8.4.219 |
| CPU / 記憶體 / 磁碟 | 4 核 x86_64 / 15.7 GB / 約 51 GB 可用 |
| Python | 3.11.18（`vision/.venv`，與主工程 `.venv` 分開） |
| 網路 | pypi、github 可達；Hugging Face 經使用者批准的專用環境開放；Roboflow、Kaggle、Zenodo、Mendeley、arXiv 不可達 |

結論：雲端只能做 CPU 小規模訓練。原需求的「初步訓練參數」在訊息中被截斷（停在「模型：優先 YOLO」），
以下參數依 CPU 預算與 RDK 相容性自行選定，並全部寫在 `configs/train/*.yaml`。

## 2. 資料來源（詳見 DATASET.md）

| 資料 | 授權 | SHA-256 | 用途 |
|---|---|---|---|
| RF100 printed-circuit-board（HF `Francesco/printed-circuit-board`） | CC BY 4.0 | `da9871a53ad9c7c2ff74b27ae932238cd6a57ceacd1abd16b492c125e55255cd` | 訓練 A（真實） |
| ParsaVictor HR（HF `ParsaVictor/pcb-component-detection`） | research-use | `0f6b4c27a24ea7d460d2ecd1c84b4f71fe42ca8e72dd4c1fa92803802ec3a17b` | 建置 `l1_parsa_hr`、實拍定性檢查；未訓練 |
| 程序化合成 IC ROI（`synth.ic_pins`，seed 0，800 張） | — | 可由 seed 重建 | 訓練 B（合成） |
| KiCad 官方 demos（`KiCad/kicad-source-mirror@0658b9a`：StickHub `cee5a90f…`） | GPL-3.0+ 專案附檔，不入庫 | 見 SYNTHETIC.md | 端到端修正驗證（合成） |

## 3. 訓練 A：L1 + L3 聯合偵測（真實資料）

設定 `configs/train/l1l3_rf100_yolo11n.yaml`：YOLO11n（COCO 預訓練 → 遷移學習）、640、batch 8、AdamW lr0 0.002、cosine、
warmup 2、50 epoch、patience 15（早停未觸發，第 46 epoch 最佳）、`max_det 1000`（單圖最多上千元件）、
增強：旋轉 ±15°、上下 / 左右翻轉、HSV（h 0.03 / s 0.6 / v 0.4）、透視 0.0005、scale 0.4、mosaic（最後 10 epoch 關閉）、seed 0、deterministic。
CPU 訓練 8,135 s（2.3 h）。checkpoint：每 epoch 更新 `last.pt` / `best.pt`；TensorBoard 事件檔與 `results.csv` 在 `runs/detect/…`。

驗證集 mAP50 走勢（epoch：1 → 8 → 15 → 22 → 29 → 36 → 43 → 50）：0.011 → 0.121 → 0.145 → 0.203 → 0.242 → 0.258 → 0.257 → 0.268，
**尚未收斂**；有 GPU 時應延長到 150–300 epoch 並提高輸入解析度。

### 結果（`runs/detect/l1l3_rf100_yolo11n_640/eval_{val,test}/metrics.json`；conf 0.001、IoU 0.7、max_det 1000）

| 切分 | P | R | mAP50 | mAP50-95 |
|---|---|---|---|---|
| val（29 板） | 0.332 | 0.332 | 0.272 | 0.145 |
| **test（29 板，未參與選模）** | 0.211 | 0.273 | **0.196** | **0.096** |

逐類（test AP50 / AP50-95）：ic **0.589 / 0.284**、connector **0.436 / 0.242**、other_component 0.185 / 0.088、capacitor 0.148 / 0.058、
test_point 0.094 / 0.050、resistor 0.068 / 0.021、pin_group 0.049 / 0.021、pad 0.001 / 0.000。

依尺寸分箱（COCO 評估，test）：

| 尺寸（原圖 640） | GT 數 | AP50 | AP50-95 | AR50-95 |
|---|---|---|---|---|
| tiny < 8 px | 10,716 | **0.018** | 0.004 | 0.019 |
| small 8–16 | 3,755 | 0.066 | 0.021 | 0.150 |
| medium 16–32 | 1,876 | 0.240 | 0.116 | 0.292 |
| large ≥ 32 | 1,939 | **0.406** | 0.223 | 0.372 |

解讀：
* 58 % 的測試目標小於 8 px（Roboflow 縮到 640 的結果），stride-8 偵測頭基本看不到 → 電阻 / 電容 / 焊盤 AP 很低。
  這是**資料解析度的上限**，不是模型選錯；高解析來源（ParsaVictor 1024 切片同類元件大 2.5–3 倍）或實拍高解析 + 切片才能解決。
* IC、連接器（≥ 16 px）已有可用的 ROI 品質（召回 0.70–0.71），足以作為 L3 精定位的入口；但 0.59 的 AP50 距離產品要求還很遠。
* `pad`（RF100 的成對空焊盤，僅 876 個訓練樣本、標註不一致）幾乎學不到；`test_point` 在 val / test 差異大（0.36 vs 0.09），板間差異大、樣本少。
* RF100 的 val / test 只有 29 塊板，指標變異大；需要更多板子的真實測試集。

推理速度（本機 CPU，PyTorch，640）：推理約 29 ms / 張；後處理（conf 0.001、max_det 1000 的 NMS）56–75 ms / 張。
ONNX（onnxruntime CPU）延遲見 §6。

## 4. 訓練 B：L3 引腳關鍵點（**純合成**）

設定 `configs/train/l3_synth_pins_pose_yolo11n.yaml`：YOLO11n-Pose（COCO-Pose 預訓練）、384、batch 16、30 epoch、旋轉 ±180°、
關閉翻轉；2 個關鍵點（contact、tip）。CPU 3,228 s（與 A 並行、2 執行緒）。

| 切分（合成） | box mAP50 | box mAP50-95 | pose mAP50 | pose mAP50-95 |
|---|---|---|---|---|
| val | 0.960 | 0.566 | 0.981 | 0.974 |
| test | 0.924 | 0.541 | 0.965 | 0.955 |

### 兩條 L3 路線在同一合成測試集的比較（`reports/pose_vs_refine_synth.json`）

| 封裝 | Pose 召回 | Pose 誤檢 / 張 | Pose 橫向誤差 中位 / p95（mm） | OpenCV 召回 | OpenCV 誤檢 / 張 | OpenCV 橫向誤差 中位 / p95（mm） |
|---|---|---|---|---|---|---|
| SOIC | 0.978 | 0.94 | 0.043 / 0.151 | 0.657 | 0.94 | 0.003 / 0.079 |
| SSOP | 0.958 | 3.27 | 0.047 / 0.159 | 0.552 | 0.09 | 0.001 / 0.008 |
| TSSOP | 0.996 | 1.15 | 0.036 / 0.098 | 0.504 | 0.08 | 0.001 / 0.005 |
| QFP | 0.971 | 8.20 | 0.052 / 0.192 | 0.439 | 0.50 | 0.002 / 0.008 |
| QFN | 0.890 | 4.10 | 0.023 / 0.147 | 0.425 | 0.00 | 0.002 / 0.010 |
| SOT | 0.944 | 0.28 | 0.023 / 0.058 | 0.481 | 0.11 | 0.003 / 0.008 |
| DIP | 1.000 | 1.06 | 0.044 / 0.128 | 0.515 | 0.25 | 0.003 / 0.503 |
| BGA | —（0 誤檢） | 0.00 | — | — | 0.00 | — |

結論（合成）：**Pose 找得到、OpenCV 量得準**。關鍵點模型召回高但橫向誤差約 0.04 mm（p95 到 0.19 mm，0.5 mm pitch 不可接受），
且誤檢多；OpenCV 召回低但橫向誤差約 0.002 mm。建議下一版做**混合**：Pose 提供每根引腳的粗位置與數量（取代 OpenCV 的分割與分組），
OpenCV 在每根引腳的小視窗內做子像素質心，再用 KiCad pitch / 腳數做一致性檢查。

## 5. OpenCV 精定位（合成 + 實拍定性）

### 合成（`reports/refine_synth.json`，每種封裝 40 張，ROI = 真值本體框 ±10 % 抖動）

| 封裝 | ok 比例 | 引腳召回 | 誤檢 / 張 | 橫向誤差 中位 / p95（px） | ok 時橫向 p95（mm） |
|---|---|---|---|---|---|
| SOIC | 0.58 | 0.59 | 0.75 | 0.035 / 0.19 | 0.010 |
| SSOP | 0.40 | 0.44 | 0.30 | 0.032 / 0.10 | 0.007 |
| TSSOP | 0.45 | 0.49 | 0.30 | 0.032 / 0.12 | 0.006 |
| QFP | 0.33 | 0.58 | 0.25 | 0.032 / 0.11 | 0.006 |
| QFN | 0.48 | 0.40 | 0.35 | 0.057 / 0.19 | 0.010 |
| SOT | 0.43 | 0.48 | 0.55 | 0.042 / 4.16 | 0.009 |
| DIP | 0.63 | 0.63 | 0.35 | 0.039 / 0.16 | 0.011 |
| BGA | **0.00** | — | **0.00** | — | — |

加 pitch 先驗（模擬 KiCad + 標定比例，`refine_synth_prior.json`）幫助有限；SOT-23 同側兩腳間距為 2×pitch，先驗會誤判，需用 footprint 實際座標而非單一 pitch。

### 實拍定性（`reports/refine_real_parsa_qualitative.json`、`reports/figures/refine_real_qualitative.jpg`）

ParsaVictor 測試切片中 60 顆 IC（真值框當 ROI，無引腳真值）：**ok 4 / 60**、不 ok 28、無引腳 28。
過程中發現並修正兩類危險誤判：(1) 本體上的白色印字被當成引腳；(2) 深色板面使暗區連到鄰近元件，別的元件焊盤被當成引腳。
修正後兩者都轉為「不 ok」（失效關閉），並加了單元測試。**OpenCV v0 在實拍影像上的可用率很低，但不會把錯誤接觸點標成可用**；
真實可用性必須靠實拍資料 + KiCad 先驗 + 混合方法再驗證。

## 6. 強健性與延遲

（見下方 §6.1、§6.2；由 `pcb_vision.robustness` 與 `export.onnx_latency` 產生。）

## 7. 端到端修正（合成，KiCad 渲染，見 SYNTHETIC.md）

裸板：65 個焊盤被採用，全域修正在板中心的誤差 12.5 µm、角度誤差 0.010°；有元件本體時（只用測點 / 連接器）：8 個採用，36 µm。

## 8. 已知問題

1. 訓練 A 未收斂、輸入解析度受 RF100 縮圖限制；tiny 目標幾乎無法偵測。
2. `pad` / `pin_group` 的 RF100 標註語意與本專案需要的不一致，只能當粗 ROI。
3. L2 封裝分類沒有訓練資料，目前是啟發式。
4. OpenCV 精定位在實拍影像上 ok 率約 7 %（60 顆中 4 顆）。
5. ParsaVictor 第三方權重未評估（pickle 安全，需使用者同意）；其資料授權限研究用途。
6. 合成資料與實拍的領域差距大；所有合成數字不可外推。
7. 沒有 RDK 板端量化（INT8）結果；YOLO26 在 X5 量化對小目標損失大的結論來自官方 Model Zoo 表，非本次實測。
