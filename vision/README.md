# pcb_vision — PiPER X PCB 探針系統的 YOLO 視覺實驗模組（獨立、未接入主工程）

PCB 晶片自動化探針檢測的視覺部分：**元件識別**（L1）、**封裝與可接觸性**（L2）、**引腳 / 焊盤 / 測點精定位**（L3），
輸出「相對 KiCad 名義座標的視覺修正候選」。分支 `feature/yolo-pcb-vision`。

> **與主工程解耦**：本目錄不 import ROS、不讀寫 `src/pcb_probe`、不改 `compose.yaml` / `docker/` / `piper.repos` / 任何既有檔案。
> 是否接入主工程、如何接入，見 [docs/INTEGRATION.md](docs/INTEGRATION.md)，需另行批准。
>
> **YOLO 框中心永遠不是探針接觸點**；接觸點只來自 OpenCV 精定位或關鍵點模型，且必須通過品質檢查並有標定（`interface.apply_contact_rules`）。
> 目前所有結果都是**離線 / 虛擬驗證**；合成資料結果不代表真實精度；沒有任何真機或 RDK 板端驗證。

## 分層架構

```
整板影像 ──► L1 YOLO11n（切片推理 infer/sliced.py）── ic / resistor / capacitor / connector / test_point / pad / pin_group …
              │ IC ROI                                   │ 測點 / 焊盤 ROI（或 KiCad 名義位置投影的 ROI）
              ▼                                          ▼
          L3 refine/pins.py（OpenCV）              refine/pads.py（加權質心 / 擬圓）
          金屬遮罩 → 方向估計 → 去絲印 → 逐邊引腳         │
          → 子像素橫向位置 → 物理約束過濾 → 品質旗標        │
              │ L2 封裝啟發式 / KiCad footprint             │
              ▼                                          ▼
          interface.py：ContactCandidate（usable_for_probe 由硬性規則決定）
              ▼  calib.py（影像 ↔ pcb 單應）  correction.py（名義 ↔ 觀測配對、RANSAC 全域修正、逐點殘差）
          VisionObservation JSON（schema pcb_vision.observation/0.1）──► 未來 ROS 2 包裝 ──► pcb_probe（需批准）
```

## 快速開始（Linux / macOS；本機 Python 3.11）

```bash
cd vision
./scripts/setup_env.sh                                  # .venv + 鎖版本依賴，並印出環境檢查（GPU / CUDA / 記憶體 / 磁碟 / 網路）
.venv/bin/python -m pcb_vision.data.download rf100_pcb  # 下載登記過的公開資料（驗 SHA-256）
.venv/bin/python -m pcb_vision.data.build configs/datasets/l1l3_rf100.yaml
.venv/bin/python -m pcb_vision.train configs/train/l1l3_rf100_yolo11n.yaml           # 自動選 CPU / GPU、訓練、評估、匯出 ONNX
.venv/bin/python -m pcb_vision.train configs/train/l1l3_rf100_yolo11n.yaml --resume  # 斷點續訓
.venv/bin/python -m pcb_vision.evaluate weights/l1l3_rf100_yolo11n_640.pt data/built/l1l3_rf100/data.yaml --split test
.venv/bin/python -m pcb_vision.infer.pipeline board.jpg --l1 weights/l1l3_rf100_yolo11n_640.pt --out obs.json --viz viz.jpg
.venv/bin/python -m pytest -q tests                      # 39 項單元測試（不需模型 / GPU）
```

完整重現（資料 → 兩次訓練 → 強健性 → 合成驗證 → 測試）：`./scripts/reproduce.sh`。

## v0.1 結果摘要（詳見 [docs/TRAINING_REPORT.md](docs/TRAINING_REPORT.md)）

| 項目 | 結果 | 性質 |
|---|---|---|
| 雲端環境 | 無 GPU / CUDA；4 核 CPU、15.7 GB RAM | 實測 |
| 訓練 A：YOLO11n L1+L3（RF100，板級切分） | test mAP50 0.196 / mAP50-95 0.096；IC AP50 0.589、connector 0.436；**< 8 px 目標 AP50 0.018**（資料已被縮到 640） | 真實資料，未收斂（CPU 50 epoch） |
| 強健性（真實測試集 + 擾動） | 光照 / 反光 / 陰影 / 阻焊色 / 傾斜影響 ≤ 8 %；運動模糊 −53 %、失焦 −27 %、旋轉 30° −19 % | 真實 + 人為擾動 |
| 訓練 B：YOLO11n-Pose 引腳關鍵點 | pose mAP50 0.965；橫向誤差中位約 0.04 mm | **純合成** |
| OpenCV 引腳精定位 | 橫向誤差中位約 0.002 mm（合成）；召回 40–66 %；BGA 0 誤檢 | 合成 |
| OpenCV 精定位（實拍定性） | 60 顆 IC 中 ok 4 顆；危險誤判已修正為失效關閉 | 真實，無真值 |
| KiCad 端到端修正 | 裸板全域修正誤差 12.5 µm | 合成 |
| ONNX CPU 延遲 | YOLO11n 640：23 ms（4 執行緒）；Pose 384：9.4 ms | 實測（雲端 x86） |

## 目錄

```
vision/
├── pcb_vision/
│   ├── data/          records、formats（COCO/VOC/YOLO detect+pose）、download、clean（映射 + QA）、dedup、split（分組）、
│   │                  stats、tiling、augment（環境擾動 / 強健性集）、visualize、preannotate（半自動標註）、build（整條流程）
│   ├── synth/         ic_pins（程序化封裝 + 解析真值）、kicad_render（.kicad_pcb 解析與 2D 渲染）、
│   │                  eval_refine / eval_pose / eval_correction（合成驗證）
│   ├── refine/        pins（引腳精定位）、pads（焊盤 / 測點 / 基準點 / 針尖）
│   ├── infer/         sliced（切片推理 + 合併）、pipeline（L1 → L2 → L3 → JSON）
│   ├── train.py  evaluate.py（含微小目標分箱）  robustness.py  export.py  env.py
│   ├── interface.py（對外 JSON + 接觸規則）  calib.py（單應 / 視差）  correction.py（RANSAC 修正）
├── configs/  taxonomy.yaml、sources/*.yaml（來源 / 授權 / 映射）、datasets/*.yaml、train/*.yaml、annotation/（Label Studio / CVAT）
├── docs/     RESEARCH、MODEL_SELECTION、DATASET、ANNOTATION_GUIDE、SYNTHETIC、TRAINING_REPORT、INTEGRATION
├── reports/  合成驗證與強健性的 JSON 結果（入庫）
├── weights/  挑選後的權重 + MODEL_CARD.md（SHA-256）
├── tests/    pytest
└── scripts/  setup_env.sh、reproduce.sh
（data/、runs/、.venv/ 不入庫）
```

## 文件

| 文件 | 內容 |
|---|---|
| [docs/RESEARCH.md](docs/RESEARCH.md) | 公開資料集 / 預訓練模型 / 論文調研；裸板缺陷 vs 裝配元件 vs 引腳級的區分；RDK Model Zoo 核對 |
| [docs/MODEL_SELECTION.md](docs/MODEL_SELECTION.md) | YOLOv5 / v8 / 11 / 12 / 26 / OBB / Pose 比較、RDK BPU 相容性、授權 |
| [docs/DATASET.md](docs/DATASET.md) | 資料流程、類別映射、清洗 / 去重 / 洩漏發現、統計、切分、強健性 |
| [docs/ANNOTATION_GUIDE.md](docs/ANNOTATION_GUIDE.md) | 真實影像採集協定、CVAT / Label Studio 標註規範、半自動標註 |
| [docs/SYNTHETIC.md](docs/SYNTHETIC.md) | KiCad / 程序化合成的可行性與結果、限制 |
| [docs/TRAINING_REPORT.md](docs/TRAINING_REPORT.md) | 環境、訓練設定、資料來源、權重、評估結果、已知問題 |
| [docs/INTEGRATION.md](docs/INTEGRATION.md) | 對外 JSON 介面、ROS 2 包裝設計、pcb_probe 使用方式、接入前驗收條件 |

## 授權提醒

Ultralytics（YOLO11 等）為 AGPL-3.0；以其訓練的權重對外提供需開源或購買授權。RF100 資料 CC BY 4.0；
ParsaVictor 資料僅限研究 / 內部工程用途。詳見 [docs/MODEL_SELECTION.md §5](docs/MODEL_SELECTION.md)。
