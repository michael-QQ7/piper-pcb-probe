# 真實 PCB 影像採集與標註規範（CVAT / Label Studio）

公開資料沒有引腳 / 探針接觸點級的真實標註（RESEARCH.md §0），因此 L3 與最終驗收必須靠自建資料。
本規範讓採集、標註、切分、評估可以重現，並與 `configs/taxonomy.yaml` 一致。

## 1. 採集協定

| 項目 | 規定 | 理由 |
|---|---|---|
| 相機位置 | 盡量**正對板面**（光軸與板法線夾角 < 5°）；記錄實際角度 | 單應只對板面成立；引腳肩部高度 h 造成視差 ≈ h·tan(角度)（calib.parallax_error_m） |
| 解析度目標 | L1 整板：0402 元件 ≥ 12 px；L3 ROI：**≥ 20 px / mm**（0.5 mm pitch ≥ 10 px） | stride-8 偵測頭與 refine 的最低需求；合成評估在 6–50 px/pitch 範圍 |
| 光源 | 漫射環形光 + 一組低角度側光；每塊板至少 3 種光照（正常 / 偏暗 / 強反光） | 金屬反光、陰影的強健性 |
| 姿態變化 | 每塊板：0°、90°、任意小角度（±15°）、輕微傾斜（< 5°） | PCB 旋轉、相機傾斜 |
| 對焦 | 每批記錄一張失焦 / 輕微運動模糊影像（標 `blurred`） | 模糊強健性 |
| 遮擋 | 有探針 / 線材入鏡的影像保留，標 `occluded` | 探針工作時的真實狀況 |
| 板子多樣性 | 綠 / 藍 / 黑 / 紅 / 白阻焊；HASL / ENIG / OSP；DIP / SOIC / TSSOP / QFP / QFN / BGA 各至少 5 顆 | 顏色與封裝泛化 |
| 標定影像 | 每次相機移動後，拍棋盤格或用板上 ≥ 4 個 fiducial / 測點（KiCad 已知座標）求 H | 修正輸出需要 calibration = calibrated |
| 檔名 | `<board_id>__<batch>__<seq>.png`，例：`B007__2026-12-01a__0003.png` | `group_regex` 依 board_id 分組切分 |
| 中繼資料 | 每批一份 `capture.yaml`：相機、鏡頭、曝光、光源、px/mm、角度、KiCad 檔名與 commit | 追溯與分層評估 |

**切分**：一律以 `board_id` 分組（同一塊實體板的所有影像只在一個切分），建議 70/15/15；另外保留**整批未見過的板型**當最終測試集。

## 2. 類別與幾何定義

| 類別 | 形狀 | 框的定義 | 關鍵點 | 屬性 |
|---|---|---|---|---|
| `pcb_board` | 框 / OBB | 板外框 | — | — |
| `ic` | 框（斜放時可用 OBB） | **本體 + 外露引腳**的外接框 | — | `package`、`accessible`、`ref`（KiCad 位號，例 U3） |
| `resistor` / `capacitor` / `other_component` | 框 | 本體 + 兩端電極 | — | — |
| `connector` | 框 | 本體（含可見針腳） | — | — |
| `fiducial` | 框 | 銅點 + 阻焊開窗外圓 | `center` | `ref` |
| `test_point` | 框 | 外露金屬區 | `center` | `ref`（TP 編號） |
| `pin_lead` | 框 + 2 關鍵點（CVAT skeleton） | 單根引腳由本體邊緣到腳尖（含下方焊盤可見部分） | `contact` = 腳掌中心（腳尖往內約 30 % 可見長度，落在焊盤上）、`tip` = 腳尖外端中點 | `ref`（U3.12）、`accessible` |
| `pin_group` | 框 | 一整排引腳 / 排針（只作 ROI） | — | — |
| `pad` | 框 | 單一外露焊盤（未被元件覆蓋部分） | `center` | `ref`（R5.1） |
| `probe_tip` | 框 | 針尖附近 2× 針徑 | `probe_tip_point` | — |

規則：
1. 框要**緊貼**可見邊界（誤差 ≤ 1 px）；被截斷 / 遮擋 > 60 % 標 `truncated` / `occluded`，不要猜測不可見部分。
2. **BGA 的焊球不可見 → 不標引腳**，`accessible = none`；QFN 只標外露側焊盤，`accessible = partial`；底部散熱焊盤不標。
3. 等效邊長 < 4 px 的目標標 `difficult`（評估時另計）。
4. 關鍵點只在**確實可見**時標（v = 2）；被遮擋但可推斷標 v = 1；否則不標。
5. `ref` 必須與 KiCad 一致，這是之後「名義 ↔ 觀測」配對與誤差統計的依據。
6. 同一影像先標 L1，再對每顆 IC 放大到 ≥ 400 % 標 L3。

## 3. 工具設定

* **Label Studio**：`configs/annotation/label_studio.xml`（框、旋轉框、關鍵點、逐框 `package` / `accessible` / flags / `ref`）。
* **CVAT**：`configs/annotation/cvat_labels.json`（Project → Raw labels 貼上；`pin_lead` 為 skeleton：contact、tip）。
* 匯出格式：CVAT「COCO 1.0 / COCO Keypoints 1.0」或 Label Studio「COCO」→ `pcb_vision.data.formats.read_coco` 讀入 →
  寫一份 `configs/sources/<name>.yaml`（`format: coco`、`group_regex: '^([^_]+)__'`、`class_map`）→ `pcb_vision.data.build`。

## 4. 半自動標註流程

```bash
# 1) 以現有 L1 模型預標註（大圖自動切片）
.venv/bin/python -m pcb_vision.data.preannotate data/capture/B007 \
    --weights weights/l1l3_rf100_yolo11n_640.pt --out data/annotate/B007 --board-id B007 --batch 2026-12-01a
# 2) Label Studio：匯入 data/annotate/B007/label_studio_tasks.json（含 predictions，可一鍵接受 / 修正）
#    或 CVAT：上傳影像後 Actions → Upload annotations → COCO 1.0 → cvat_coco_preannotations.json
# 3) 人工逐張修正（預標註框一律要看過；L3 關鍵點必須人工點）
# 4) 匯出 COCO → build → train；修正後的資料才可進訓練集
```

另可用 KiCad 引導：以 `synth/kicad_render.load_board` 取得每個焊盤 / 測點的名義 pcb 座標，經標定的 H 投影到影像，
作為 L3 關鍵點的**初始位置**（人工再拖到實際位置），大幅減少點擊次數。

## 5. 品質檢查（每批）

1. `python -m pcb_vision.data.build <dataset.yaml>` 的 `manifest.json → steps.qa`：越界、退化框、重複框、極小框、極端長寬比數量。
2. `python -m pcb_vision.data.visualize <data.yaml> --split train --crop pin_lead`：抽查微小目標的定義是否一致。
3. 10 % 影像由第二人複標，計算框 IoU（目標 ≥ 0.85）與關鍵點距離（目標 ≤ 1 px 或 ≤ 0.05 mm）；不合格整批退回。
4. `dedup` 報告中跨板的近似重複必須人工確認（是否重複拍攝 / 檔名錯誤）。
