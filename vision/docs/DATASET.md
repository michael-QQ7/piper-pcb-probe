# 資料集處理流程與統計

## 1. 流程（可重現）

```
configs/sources/<src>.yaml          來源登記：網址、SHA-256、授權、格式、分組規則、類別映射
        │  python -m pcb_vision.data.download <src>       下載 → 驗 SHA-256 → 安全解壓（拒絕路徑穿越）→ SOURCE.json
        ▼
configs/datasets/<ds>.yaml          資料集：來源組合、統一類別、QA、去重、（切片）、切分規則
        │  python -m pcb_vision.data.build <ds.yaml>
        ▼  讀 COCO / YOLO / VOC → 類別映射 → QA 修正 → 去重（完全相同刪除；近似重複併組）→（切片）→ 分組切分 → 防洩漏檢查
data/built/<ds>/                    images/{train,val,test}（symlink）、labels/、annotations/{split}.json（COCO）、
                                    data.yaml、manifest.json（來源 / 授權 / SHA-256 / 各步驟報告 / 每切分群組清單）、stats.md
```

其他工具：`data.visualize`（抽查拼貼、指定類別裁切）、`data.augment`（環境擾動、強健性測試集）、`data.tiling`（高解析切片）、
`data.formats`（COCO ↔ VOC ↔ YOLO detect / pose 互轉）、`data.preannotate`（半自動標註）。全部有單元測試（`tests/`）。

## 2. 已建置的資料集

| 資料集 | 來源（授權） | 類別 | 影像 train / val / test | 群組（板）| 用途 |
|---|---|---|---|---|---|
| `l1l3_rf100` | RF100 printed-circuit-board（CC BY 4.0） | ic、resistor、capacitor、connector、test_point、other_component、pad、pin_group | 468 / 102 / 102 | 135 / 29 / 29 | **訓練 A**（已訓練） |
| `l1_parsa_hr` | ParsaVictor HR（research-use） | ic、resistor、capacitor、connector、other_component | 2,963 / 321 / 280 | 358 / 46 / 44 | 建好未訓練（CPU 無法在合理時間內完成，留給 GPU） |
| `synth_pins` | 程序化合成（synthetic） | pin_lead（關鍵點 contact、tip） | 564 / 125 / 111 | — | 訓練 B（YOLO11n-Pose，只驗證管線） |

### 類別映射（RF100 → 統一）

| 原類別 | 統一 | 說明 |
|---|---|---|
| IC、iC | ic | 大小寫重複 |
| Resistor、Resistor Jumper、Resistor Network | resistor | Resistor Jumper 實為一般晶片電阻（37k 個） |
| Capacitor、Capacitor Jumper、Electrolytic Capacitor | capacitor | |
| Connector | connector | |
| Test Point | test_point | |
| **Pads** | **pad** | 目視核對：多為**未貼件的成對空焊盤**，框住整組 |
| **Pins** | **pin_group** | 目視核對：框住**整組**排針 / 直插焊點（不是單根晶片引腳），所以不映射成 pin_lead |
| Diode、Transistor、Led、Inductor、Ferrite Bead、Clock、Button、Switch、Jumper、EM | other_component | |
| Unknown Unlabeled（982）、printed-circuit-board（超類別） | 丟棄 | 計入 manifest `remap.dropped` |

ParsaVictor：Resistor → resistor；Capacitor、Electrolytic → capacitor；IC → ic；Connector → connector；其餘 → other_component；
**Marker 丟棄**（混合絲印標記與基準點，不能當 fiducial）。

## 3. 清洗、去重與防洩漏的實際發現

| 資料集 | QA | 去重 | 洩漏處理 |
|---|---|---|---|
| RF100 | 極小框（< 2 px）277、極端長寬比 135、同類重複框（IoU > 0.95）刪除 5 | 完全相同 0；近似重複 50 群 / 54 對；**6 組跨名稱的同一塊板**被併組（例 `ArduinoMega_Bottom` ≈ `ArduinoMega_Bottom_png`、`DuetWIFI_Top` ≈ `DuetWIFI_Top_png`） | 重新分組切分，無洩漏 |
| ParsaVictor HR | 無標註切片 195、越界裁切 2,064（切片邊界框）、極端長寬比 1 | **48 張位元組完全相同**已刪；近似重複 66 群；**10 組跨來源同板**（`dhbw__pcb44` ≈ `parsa__pcb44` 等） | 作者原始「板級切分」中這些重複板跨了 train / test → 從 test 剔除 6 張（`resolve_leaks: drop_from_eval`）；**作者公布的 test 指標可能略偏樂觀** |

另外兩個重點：
* RF100 原圖已被 Roboflow **拉伸**為 640×640（長寬比失真）；被動元件中位邊長 6–7 px、p10 約 4 px，屬極端微小目標。
  切片對它無效（細節已在縮圖時遺失），這也是 RF100 上 mAP 偏低的主因之一（RESEARCH.md §4）。
* ParsaVictor 與 RF100 有**相同來源的板子**（Arty、ATTIOT、ArduinoMega、DuetWIFI…）。兩者**不可**一個拿來訓練、一個拿來當獨立測試；
  合併訓練時要先做跨資料集去重（`build` 的近似重複併組會自動處理同解析度的情況，跨解析度需降低 dHash 尺寸或人工比對）。

## 4. 統計（尺寸 = 等效邊長 √(w·h)）

### l1l3_rf100（原圖 640）

| 切分 | 影像 | 群組 | 標註 | 每張平均 / 最多 |
|---|---|---|---|---|
| train | 468 | 135 | 100,015 | 214 / 1,029 |
| val | 102 | 29 | 14,755 | 145 / 506 |
| test | 102 | 29 | 18,286 | 179 / 723 |

測試集各類（px）：

| 類別 | 數量 | 中位 | p10 | p90 | tiny<8 | small8-16 | medium16-32 | normal32-96 | large≥96 |
|---|---|---|---|---|---|---|---|---|---|
| resistor | 7,865 | 6.4 | 4.0 | 9.3 | 6,340 | 1,343 | 128 | 54 | 0 |
| capacitor | 6,782 | 6.9 | 4.4 | 19.6 | 4,305 | 1,715 | 478 | 272 | 12 |
| ic | 1,660 | 32.2 | 18.0 | 79.9 | 8 | 102 | 711 | 784 | 55 |
| other_component | 706 | 13.6 | 8.5 | 33.1 | 29 | 425 | 172 | 76 | 4 |
| pin_group | 501 | 28.0 | 9.9 | 67.7 | 9 | 93 | 177 | 203 | 19 |
| connector | 500 | 74.4 | 33.2 | 136.8 | 0 | 9 | 37 | 291 | 163 |
| test_point | 194 | 18.6 | 15.4 | 20.4 | 0 | 30 | 164 | 0 | 0 |
| pad | 78 | 10.0 | 7.2 | 23.0 | 25 | 38 | 9 | 6 | 0 |

（完整 train / val / test 表見 `data/built/l1l3_rf100/stats.md`，由 build 自動產生。）

### l1_parsa_hr（1024 切片；尺寸以 1024 計）

| 切分 | 影像 | 群組 | 標註 | resistor 中位 px | capacitor 中位 px | ic 中位 px |
|---|---|---|---|---|---|---|
| train | 2,963 | 358 | 87,316 | 17.7 | 31.7 | 70.3 |
| val | 321 | 46 | 9,522 | 17.8 | 22.2 | 72.7 |
| test | 280 | 44 | 9,899 | 24.3 | 27.9 | 72.2 |

同樣的元件在高解析切片中約大 2.5–3 倍（resistor 6.4 → 17.7 px），這是此資料集值得在 GPU 上訓練的原因。

## 5. 切分規則

* 預設 70 / 15 / 15，以 `group`（板 / 板型 / 採集批次）分組，`check_no_leak` 必須為空，否則建置失敗。
* `stratify: all`（預設）：依類別稀有度，盡量讓每個切分都有含該類的群組；`stratify: rare` 為 v0.1 行為（訓練 A 使用，保留以便重現）。
* 近似重複（dHash Hamming ≤ 6，RF100；ParsaVictor 用 4）的影像強制同群組。
* `mode: keep_original` 沿用作者切分，但仍跑防洩漏檢查；洩漏時可 `resolve_leaks: drop_from_eval`。

## 6. 實際環境擾動與強健性測試

`pcb_vision.data.augment` 提供：dark / bright（光照）、glare（金屬反光）、shadow（遮光）、rotate30（旋轉）、tilt（相機傾斜）、
defocus / motion（模糊）、occlusion（探針 / 線材遮擋）、blue_mask / black_mask（阻焊顏色）、noise_jpeg。
幾何擾動同步變換框與關鍵點（單元測試驗證）。Ultralytics 線上增強另外設定：旋轉 ±15°、上下 / 左右翻轉、HSV、透視 0.0005、mosaic。

`python -m pcb_vision.data.augment data/built/l1l3_rf100/data.yaml --split test` 產生 `robust/<op>/` 強健性測試集，
各自評估以量化 mAP 下降（結果見 TRAINING_REPORT.md）。**這是「真實影像 + 人為擾動」，不等同新的實拍資料。**

## 7. 合成資料

見 SYNTHETIC.md。合成影像在 manifest / data.yaml 標記 `synthetic: true`，評估必須與真實資料分開報告。
