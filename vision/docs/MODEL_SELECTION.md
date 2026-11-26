# 模型選型（YOLOv5 / v8 / 11 / 26 / OBB / Pose）

> 依據：RDK X5 官方 Model Zoo 實測表（見 RESEARCH.md §5，已核對原始碼 commit `4f378d7`）、Ultralytics 官方 COCO 指標、
> 本次 CPU 實測（TRAINING_REPORT.md）。**不因為版本較新就選用**；以「RDK BPU 有官方轉換 + 板端驗證」為硬門檻。

## 1. 比較表（640×640；RDK 數字為 X5 BPU、COCO 80 類）

| 模型 | COCO mAP50-95（FP32，Ultralytics） | X5 BPU 延遲（1 執行緒） | X5 INT8 精度保留 | 參數 | 小目標能力 | 訓練成本（本機 CPU，每 epoch / 468 張 640） | RDK 支援 | 授權 |
|---|---|---|---|---|---|---|---|---|
| YOLOv5nu | 0.275 | 6.3 ms | 94.6 % | 2.6 M | 弱 | ~同 v8n | ✅ ultralytics_yolo（Detect） | AGPL-3.0 |
| YOLOv5su | 0.362 | 12.3 ms | 97.8 % | 9.1 M | 中 | ~3× n | ✅ | AGPL-3.0 |
| **YOLOv8n** | 0.306（Model Zoo 量測） | **7.0 ms** | 95.4 % | 3.2 M | 中 | ~2.2 min | ✅ Detect / Seg / **Pose** / Cls | AGPL-3.0 |
| YOLOv8s | 0.384 | 13.6 ms | 96.9 % | 11.2 M | 中+ | ~3× n | ✅ | AGPL-3.0 |
| **YOLO11n** | 0.323 | 8.2 ms | 95.4 % | 2.6 M | 中 | **~2.2 min（實測）** | ✅ Detect / Seg / **Pose** / Cls | AGPL-3.0 |
| YOLO11s | 0.394 | 15.7 ms | 96.5 % | 9.4 M | 中+ | ~3× n | ✅ | AGPL-3.0 |
| YOLO12n | ~0.40（官方） | **39.4 ms** | — | 2.6 M | 中 | 慢（attention） | ✅ 但 BPU 很慢 | AGPL-3.0 |
| YOLO26n | 0.319 | 11.6 ms | **89.0 %（small 只剩 70.1 %）** | — | FP32 好、量化後差 | ~1.2× 11n | ✅ Detect / Seg / Pose / **OBB** / Cls | AGPL-3.0 |
| YOLO26s | 0.395 | 20.9 ms | 90.4 %（small 84.2 %） | — | 中+ | — | ✅ | AGPL-3.0 |
| YOLO11n-OBB | DOTA 指標 | **X5 Model Zoo 無 OBB 範例**（只有 YOLO26-OBB） | — | 2.7 M | 斜放細長目標佳 | ~1.1× | ⚠ 需自行轉換驗證 | AGPL-3.0 |
| YOLO26n-OBB | DOTA 指標 | 有官方 .bin（未列延遲） | 未列 | — | 同上 | — | ✅ | AGPL-3.0 |
| YOLOv8n-Pose / YOLO11n-Pose | COCO-Pose | 7.0 / 8.3 ms | 未列 | 3.3 / 2.9 M | 關鍵點直接回歸 | ~1.1× detect | ✅ | AGPL-3.0 |
| FCOS（Model Zoo） | — | Model Zoo 有 | — | — | — | 需另一套框架 | ✅ | Apache-2.0（FCOS 原碼 BSD） |
| YOLOX / RT-DETR / D-FINE / RF-DETR | — | **無 X5 範例** | — | — | RT-DETR 系小目標較好 | 高 | ❌ 需自行驗證 hb_mapper 算子 | Apache-2.0 |

說明：
* 「小目標能力」為綜合判斷：stride-8 head 的有效最小目標約 8 px；PCB 被動元件在 640 縮圖裡常 < 8 px，**任何 n 模型都受限**，
  主要靠切片 / 高解析輸入補。
* YOLO26 的 FP32 精度與 YOLO11 相當，但在 X5 BPU 上**較慢且 INT8 量化對小目標損失最大**（70 %），因此**不選**作主模型，
  只在需要 OBB 時考慮。

## 2. 選型結論

| 層級 | 選擇 | 理由 | 備案 |
|---|---|---|---|
| L1 全域（板 / 元件 / 測點 / 基準點） | **YOLO11n Detect**，640 輸入，**切片推理** | X5 官方驗證、8.2 ms、INT8 保留 95 %；本次已實際訓練 | YOLOv8n（BPU 最快 7.0 ms、量化最穩）；精度不夠再升 YOLO11s（15.7 ms） |
| L2 封裝 | 先用**精定位結果 + 標定比例的啟發式**（2 / 4 邊、pitch、外露長度）＋ KiCad footprint 名稱為準 | 沒有封裝級公開標註；KiCad 已知每顆 IC 的封裝 | 自建資料後訓練 YOLO11n-cls（224，X5 1.0 ms）於 IC ROI |
| L3 引腳 / 焊盤 / 測點 | **ROI（L1 或 KiCad 名義位置）+ OpenCV 精定位** 為主 | 不需要引腳級標註即可運作；合成資料上橫向誤差 p95 < 0.2 px | **YOLO11n-Pose**（X5 已驗證）作關鍵點路線：本次以合成資料驗證可訓練；有真實標註後與 OpenCV 交叉驗證 |
| 斜放晶片 / 細長引腳 | 暫不使用 OBB；由 refine 估計封裝方向（mod 90°） | X5 只有 YOLO26-OBB 有官方範例，且 YOLO26 量化對小目標不利 | 若真實場景板子大角度旋轉多，再評估 YOLO26n-OBB 於 IC ROI |
| 探針針尖 | 先用 refine_probe_tip（輪廓 + 已知探針軸方向） | 針尖在相機中的形狀固定、背景可控 | YOLO11n-Pose 單關鍵點 |

## 3. 為什麼「YOLO 框中心 ≠ 接觸點」（設計約束）

* 偵測框對微小目標的定位誤差約為框尺寸的 10–20 %，且框中心受遮擋、截斷、標註習慣（RF100 的 Pins 框住整組）影響。
* 引腳的探針接觸點在腳掌 / 焊盤上，不在框中心（框含引腳根部到腳尖）。
* 因此 `interface.apply_contact_rules` 硬性規定 `source = bbox_center` 永遠 `usable_for_probe = False`；
  只有 OpenCV 精定位或關鍵點模型、且通過自身品質檢查、且有標定時，才輸出「修正候選」。

## 4. RDK 部署路徑（本次未在板端執行）

1. 訓練環境：`ultralytics` 訓練得 `best.pt` → 用 Model Zoo `samples/vision/ultralytics_yolo/conversion/export_monkey_patch.py`
   匯出 **BPU 友善 ONNX**（拆分 bbox / cls 輸出、去 DFL 後處理）。本模組 `pcb_vision.export.export_onnx` 輸出的是**標準 ONNX**，
   用於 onnxruntime 精度 / 速度比對，不能直接給 BPU。
2. x86 開發機：`pip install rdkx5-yolo-mapper`（官方建議 Ubuntu 22.04 + Python 3.10 conda 環境，**不要在板端安裝**）→
   `mapper.py --onnx best.onnx --cal-images <20–50 張校準圖>` → `.bin`（INT8，NV12 輸入）。校準圖必須來自**真實工作站影像**。
3. 板端：Model Zoo `runtime/python`（`hbm_runtime`）或 C++；量化後在真實測試集重測 mAP 與尺寸分箱（特別是 tiny / small 箱）。
4. 若 INT8 對 tiny 箱損失過大：提高輸入解析度 / 切片、改 `--quantized int16`（mapper 參數）或只對 L3 ROI 模型用 int16。

## 5. 授權與商業使用限制

| 項目 | 授權 | 商用影響 |
|---|---|---|
| Ultralytics 套件、YOLOv5u/v8/11/12/26 權重、以其訓練出的模型 | AGPL-3.0（或付費 Enterprise License） | 產品對外提供（含網路服務）需公開完整原始碼，或購買授權 |
| RDK Model Zoo（範例、轉換腳本） | Apache-2.0 | 可商用，保留聲明 |
| RDK OpenExplore 工具鏈（hb_mapper） | 地瓜機器人條款 | 依其 EULA |
| PyTorch / torchvision / OpenCV / ONNX / onnxruntime / pycocotools | BSD / Apache-2.0 / MIT / BSD | 可商用 |
| RF100 PCB 資料 | CC BY 4.0 | 可商用，需標註出處 |
| ParsaVictor HR 資料與權重 | 研究 / 內部工程；商用需聯絡作者 | **商用前替換或取得授權** |
| 本模組程式碼 | 隨主倉庫（私有） | — |

**建議**：研究 / 驗證期使用 Ultralytics（RDK 支援最好）；若產品化且不能開源，(a) 購買 Ultralytics Enterprise License，或
(b) 改用 Apache-2.0 框架（FCOS 已有 Model Zoo 範例；YOLOX / RT-DETR 需自行驗證 BPU 算子），並全部改用自建或可商用資料重訓。
