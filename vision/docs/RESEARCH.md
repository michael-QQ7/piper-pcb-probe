# 公開資料集、預訓練模型與論文調研（2026-11-26）

> 範圍：PCB 元件識別、晶片 / 封裝識別、外露引腳與焊盤、測試點、微小目標、焊點 / 短路缺陷。
> 調研方式：WebSearch（涵蓋 GitHub、Hugging Face、Roboflow Universe、Kaggle、arXiv、IEEE、PMC / MDPI 等索引），
> 再對**本雲端環境能直接存取**的來源實際下載核對（GitHub、Hugging Face、raw.githubusercontent.com）。
> Roboflow Universe、Kaggle、Mendeley、trust-hub、Zenodo、arXiv 原站在本環境被網路策略擋住，這些來源的數字取自
> 搜尋結果 / 論文摘要，**標「未下載核對」**。IEEE Xplore、Google Scholar 只能經搜尋索引間接查。

## 0. 結論先講

1. **沒有任何公開資料集提供「單根晶片引腳 / 探針可接觸點」級的真實標註。** 最接近的是：
   * RF100「printed-circuit-board」的 `Pins` / `Pads` / `Test Point` 類別（**已下載核對**）：`Pins` 框住的是**整組**
     排針 / 直插焊點，`Pads` 多為未貼件的成對空焊盤，影像已被 Roboflow 拉伸縮到 640×640，被動元件中位邊長 6–8 px；
   * Roboflow 上的「IC legs」系列（引腳當作框，未下載核對、授權需逐一確認）；
   * FPIC（UF FICS）有 pins 標註但作者自稱 beta、數量很少，需註冊。
   → 引腳級定位必須走「YOLO 給 ROI + OpenCV / 關鍵點精定位」，並**自建真實標註**（見 ANNOTATION_GUIDE.md）。
2. **已裝配 PCB 元件識別**有可用資料與權重：ParsaVictor 高解析度資料集（458 板、10.8 萬框、1024 切片、板級切分）
   與其 YOLO26s 權重、RF100 PCB（672 張、13.4 萬框）、FICS-PCB（8,685 張、31 板、約 7.6 萬元件，需註冊）。
3. **裸板缺陷資料集（DeepPCB、PKU-Market-PCB / HRIPCB、DsPCBSD+ 等）只能偵測銅箔缺陷**（開路、短路、毛刺、缺孔…），
   **不能**定位晶片引腳；它們對本專案最多用於「短路 / 焊點缺陷」的後續功能，不作為 L1/L3 訓練資料。
4. **測試點 / 基準點**：沒有找到 PCB 專用的公開資料集（飛針、ICT 廠商資料多為私有）；RF100 有 1,289 個 `Test Point` 框
   可作起點。KiCad 檔案本身就含 TP / FID 精確座標，可以合成（見 SYNTHETIC.md）並引導 ROI。

## 1. 已裝配 PCB 元件識別（L1）

| 名稱 | 連結 | 規模 / 解析度 | 類別 | 授權 | 下載 / 本環境 | 公布精度 | 復現難度 |
|---|---|---|---|---|---|---|---|
| **RF100 printed-circuit-board v1**（原專案 pcb-2.0） | HF 鏡像 [Francesco/printed-circuit-board](https://huggingface.co/datasets/Francesco/printed-circuit-board)、[LibreYOLO 鏡像](https://huggingface.co/datasets/LibreYOLO/printed-circuit-board)；[RF100](https://github.com/roboflow/roboflow-100-benchmark) | 672 張（548/80/44）、**全部拉伸為 640×640**、133,946 框、199 個原檔名群組 | 34 類（含 IC、Resistor、Capacitor、Connector、**Pads、Pins、Test Point**、Unknown） | CC BY 4.0 | **已下載**（67 MB，SHA-256 `da9871a5…`） | RF100 基準只報 AP，無官方 PCB 權重 | 低；但原圖已縮小，微小目標上限受限 |
| **ParsaVictor PCB Component Detection (HR)** | [資料集](https://huggingface.co/datasets/ParsaVictor/pcb-component-detection)、[權重 / 程式](https://github.com/ParsaVictor/pcb-component-detection-yolo26) | 458 板 → 3,618 張 1024 切片（25 % 重疊），108k 框，**板級切分** 3005/321/292 | 13 類（Resistor、Capacitor、Electrolytic、IC、Inductor、Diode、LED、Transistor、Oscillator、Connector、Switch、Other、Marker） | 資料：research-use-mixed-sources（研究 / 教育 / 內部工程；商用需聯絡作者）；程式 MIT | **已下載**（860 MB，SHA-256 `0f6b4c27…`）；權重 20 MB ×2 已下載但**未載入**（見 §6） | 作者公布：定位器（1 類）val mAP50 0.809 / test 0.732；13 類 test mAP50 0.432（IC 0.826） | 中；T4 上 80 epoch；本環境 CPU 只能小規模 |
| FICS-PCB（UF） | [論文 ePrint 2020/366](https://eprint.iacr.org/2020/366) | 8,685 張、31 板、約 76k 元件；含光照 / 尺度 / 感測器變化 | IC、電容、電阻、電感、電晶體、二極體… | 論文 CC BY；資料條款未核對 | trust-hub 註冊下載；**本環境不可達** | PCBDet（[arXiv 2301.09268](https://arxiv.org/pdf/2301.09268)）等 | 中 |
| FPIC（UF FICS） | [arXiv 2202.08414](https://arxiv.org/pdf/2202.08414)、[資料頁](https://physicaldb.ece.ufl.edu/?p=370) | 搜尋結果：261 張高解析、93 板（另有說法不一） | 元件 + 文字（OCR）+ vias / traces / **pins（beta，數量很少）** | 需註冊，條款未核對 | **不可達** | — | 高（標註稀疏） |
| PCB-DSLR（TU Wien） | 見 FICS-PCB 論文引用 | 748 張、165 板 | **只有 IC**（最小 15 mm²；被動元件因解析度不足未標） | 研究用途 | **不可達** | — | 中 |
| PCB-METAL（UNCW，MVA 2019） | [論文](https://www.mva-org.jp/Proceedings/2019/papers/02-19.pdf)、[IEEE](https://ieeexplore.ieee.org/document/8757928) | 984 張高解析、123 板 | IC 5,844、電容 3,175、電阻 2,670、電感 542（txt + xml） | 未公開聲明 | 未找到現行下載連結 | — | 高（取得困難） |
| PCB-Vision（HZDR 2024） | [arXiv 2401.06528](https://arxiv.org/abs/2401.06528v1)、[Zenodo 10617721](https://zenodo.org/records/10617721) | 53 板 RGB + 高光譜，11.4 GB | 分割：IC、電容、連接器 | 來源互相矛盾（CC BY 4.0 / CC BY-NC-SA 4.0） | **不可達**（Zenodo 被擋） | U-Net 系列基準 | 中 |
| ElectroCom61 | [Mendeley](https://data.mendeley.com/datasets/6scy6h8sjz/2)、[PMC](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11847280/) | 2,121 張 | 61 類**散裝**電子元件（非在板上） | 未核對 | **不可達** | — | 低，但領域不符 |
| Arshia82sbn PCB YOLOv8s | [模型](https://huggingface.co/Arshia82sbn/pcb-yolov8s-detection) | 1,788 訓練 / 173 驗證張 | 21 類 | **未標授權** | 可達；未使用 | mAP50 0.619 | — |
| SanderGi PCB-Detection | [GitHub](https://github.com/SanderGi/PCB-Detection)、[OBB 資料](https://huggingface.co/datasets/SanderGi/pcb-detection-augmented-obb) | 增強後約 13 GB | **整塊板**的 OBB / 分割（不是元件） | MIT | 可達；未使用 | — | L1 的 `pcb_board` 可參考 |

Roboflow Universe 另有大量「PCB component detection」專案（21–23 類等，例如
[pcb-components-detection](https://universe.roboflow.com/cv2024-4skvf/pcb-components-detection-4sh2r)），品質、重複程度與授權差異很大，
本環境無法下載（且需 API key），列為「人工審核後再引入」的候選。

## 2. 晶片封裝 / 外露引腳 / 焊盤 / 測試點（L2 / L3）

| 名稱 | 連結 | 內容 | 標註形式 | 授權 | 狀態 | 可否直接用於「探針接觸點」 |
|---|---|---|---|---|---|---|
| RF100 `Pins` / `Pads` / `Test Point` | 同上 | Pins 1,212、Pads 1,176、Test Point 1,289 框 | **框**；Pins = 一整組排針 / 直插焊點；Pads = 成對空焊盤 | CC BY 4.0 | **已下載、已目視核對**（runs/viz/rf100_crop_*.jpg） | **否**：只能當 ROI（本模組映射為 `pin_group` / `pad` / `test_point`） |
| Roboflow「IC legs」系列 | [AI_IC_Legs_Detection8](https://universe.roboflow.com/apumviiclegscount/ai_ic_legs_detection8/dataset/1)、[IC Leg Detection](https://universe.roboflow.com/mvi-task2-project/ic-leg-detection/model/6/train/results)、[IC Detection](https://universe.roboflow.com/cf-n8nec/ic-detection-x1zxn) | 約 1,355 張「IC-legs」、Defect-IC / Perfect-IC 等 | 引腳框（非關鍵點） | 逐專案不同，未核對 | **不可達** | 否（可能可作引腳框預訓練，需人工審核） |
| PCBInspect-AI（HF） | [README](https://huggingface.co/JcProg/PCBInspect-AI/blob/main/README.md) | MountingHole、ComponentBody、SolderJoint、**Lead** | 框；YOLOv12 + RF-DETR | 未核對 | 可達；未使用 | 待核對（Lead 類可能有用） |
| 缺腳晶片偵測（YOLOv4-tiny） | [PMC10146155](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10146155/) | 缺腳檢測 | 論文自有資料 | 未公開 | — | 否 |
| ATNet DIP 引線鍵合 X 光 | [PMC10384794](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10384794/) | X 光影像打線缺陷 | — | — | — | 否（X 光、內部打線） |
| 測試點 / 基準點專用 | — | 搜尋未找到 PCB 飛針 / ICT 測點公開資料集；一般 fiducial（ArUco）資料集與 PCB 無關 | — | — | — | **需自建**（KiCad 給精確座標 → 合成 + 實拍） |

## 3. 裸板缺陷 / 焊點缺陷（不用於引腳定位）

| 名稱 | 連結 | 規模 | 類別 | 授權 | 說明 |
|---|---|---|---|---|---|
| DeepPCB | [GitHub](https://github.com/tangsanli5201/DeepPCB)、[arXiv 1902.06197](https://arxiv.org/pdf/1902.06197) | 1,500 對 640×640（模板 + 測試），線掃 CCD | open、short、mousebite、spur、pin hole、spurious copper | repo 標 MIT，但作者聲明「僅限研究」 | **裸板**；二值化影像 |
| PKU-Market-PCB / HRIPCB | [arXiv 1901.08204](https://arxiv.org/pdf/1901.08204) | 約 1,386 張高解析 | missing hole、mouse bite、open、short、spur、spurious copper | 研究用途 | 缺陷為**人工合成**（模型卡註明） |
| DsPCBSD+ | [Scientific Data 2024](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11263390/) | 10,259 張、20,276 個缺陷框 | 9 類表面缺陷 | 見論文 | 裸板 |
| PCB-Defect（Mendeley） | [PMC12756537](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12756537/) | 230 張單層板 | 表面缺陷 | 見論文 | 裸板 |
| SolDef_AI | [MDPI JMMP 8(3):117](https://mdpi.com/2504-4494/8/3/117) | 焊點影像（Mask R-CNN） | good / exc_solder / poor_solder / spike / no_good | 文章 CC BY 4.0（資料檔條款未核對） | **已裝配、焊點級**：可用於日後「焊點 / 短路」功能 |
| VisA（PCB1–PCB4） | Amazon S3（本環境可達） | 每類約 1,000 正常 + 100 異常 | 異常偵測（無元件框） | CC BY 4.0 | 已裝配板的真實高解析影像，可作**無標註域適應 / 預標註**素材 |
| keremberke yolov8 pcb-defect-segmentation | [HF](https://huggingface.co/keremberke/yolov8m-pcb-defect-segmentation) | — | dry joint、incorrect installation、PCB damage、short circuit | 未標 | 已裝配缺陷分割；不定位引腳 |
| ParsaVictor solder / bare-board defect（YOLO26） | [solder](https://github.com/ParsaVictor/pcb-solder-defect-detection-yolo26)、[bare](https://github.com/ParsaVictor/pcb-bare-board-defect-detection-yolo26) | — | 焊接 / 貼裝缺陷；銅箔缺陷 | research-use | 後續「短路 / 焊點」功能候選 |

**明確區分**：上表所有模型都**不能**定位晶片引腳或給出探針接觸點；把缺陷模型當引腳定位器是錯誤用法。

## 4. 微小目標相關研究

* 解析度比模型更關鍵：ParsaVictor v1（640 匯出、0402 約 6 px）→ v2（原解析度 1024 切片、中位 19 px）IC mAP50 0.638 → 0.826。
  本模組因此預設「高解析來源 + 切片訓練 / 推理」。
* SAHI 切片推理：CEUR-WS 短文（[Vol-4222/short10](https://ceur-ws.org/Vol-4222/short10.pdf)）在 PCB 缺陷上驗證「細節仍在時切片幾乎完全恢復偵測、
  細節已在縮圖時遺失則收益有限」——與 RF100（已縮到 640）的情況一致。
* 小目標 YOLO 變體：加 P2 高解析頭（如 GCC-YOLO，[PMC10276043](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10276043/)）、
  SME-YOLO（[arXiv 2601.11402](https://arxiv.org/abs/2601.11402)）。加 P2 會改變輸出頭，**RDK Model Zoo 的現成轉換腳本不一定支援**，列為第二階段實驗。
* 2026 新文獻：PCB-MC 缺件分析（[arXiv 2609.39427](https://arxiv.org/pdf/2609.39427)，以 RF100 PCB 為基礎加缺件標註）。

## 5. RDK（地瓜機器人）官方 Model Zoo 支援（**已核對原始碼**）

來源：GitHub `D-Robotics/rdk_model_zoo`，`rdk_x5` 分支 commit `4f378d7`（2026-10-12），Apache-2.0。

| 系列 | RDK X5 板端驗證的任務 | 備註 |
|---|---|---|
| `samples/vision/ultralytics_yolo` | Detect：YOLOv5u / v8 / v9 / v10 / **11** / 12 / 13；Seg：v8 / v9 / 11；**Pose：v8 / 11**；Cls：v8 / 11 | `export_monkey_patch.py` 匯出 BPU 友善 ONNX → `mapper.py`（hb_mapper）→ `.bin`；輸入 NV12 |
| `samples/vision/ultralytics_yolo26` | Detect / Seg / Pose / **OBB** / Cls，n–x 全尺寸 | X5 上**唯一有官方 OBB** 的系列 |
| 其他偵測器 | `yolov5`（原版）、`fcos`、`yoloe`、`yoloworld` | 無 YOLOX / RT-DETR 範例 |

X5 BPU 實測（Model Zoo evaluator 表，640×640、COCO 80 類）：

| 模型 | BPU 延遲 / 吞吐（1 執行緒） | 2 執行緒吞吐 | COCO mAP50-95 FP32 → BPU INT8（保留率） | 參數量 |
|---|---|---|---|---|
| YOLOv5nu | 6.3 ms / 157 FPS | 292 FPS | 0.275 → 0.260（94.6 %） | 2.6 M |
| **YOLOv8n** | 7.0 ms / 142 FPS | 247 FPS | 0.306 → 0.292（95.4 %） | 3.2 M |
| YOLOv8s | 13.6 ms / 74 FPS | 93 FPS | 0.384 → 0.372（96.9 %） | 11.2 M |
| YOLOv10n | 8.7 ms / 114 FPS | 172 FPS | 0.387 → 0.357（92.3 %） | 2.3 M |
| **YOLO11n** | 8.2 ms / 122 FPS | 189 FPS | 0.323 → 0.308（95.4 %） | 2.6 M |
| YOLO11s | 15.7 ms / 63 FPS | 78 FPS | 0.394 → 0.380（96.5 %） | 9.4 M |
| YOLO12n | 39.4 ms / 25 FPS | 27 FPS | — | 2.6 M |
| YOLO26n | 11.6 ms / 86 FPS | 104 FPS | 0.319 → 0.284（89.0 %）；**small 物件 0.107 → 0.075（70.1 %）** | — |
| YOLO26s | 20.9 ms / 48 FPS | 53 FPS | 0.395 → 0.357（90.4 %）；small 84.2 % | — |
| YOLOv8n-Pose / YOLO11n-Pose | 7.0 / 8.3 ms | 242 / 182 FPS | — | 3.3 / 2.9 M |

**關鍵發現**：YOLO26 在 X5 上比 YOLO11 慢約 40 %，且 INT8 量化後**小目標精度只保留 70 %**（YOLO26n），對 PCB 微小目標不利；
YOLOv8n / YOLO11n 量化保留率約 95 %。這是本模組選 YOLO11n（主）/ YOLOv8n（備）而非 YOLO26 的主因，詳見 MODEL_SELECTION.md。

## 6. 預訓練權重的安全與授權

* `.pt` 是 Python pickle：**載入即可能執行任意程式碼**。本次只載入 Ultralytics 官方 release 的 `yolo11n.pt` / `yolo11n-pose.pt`
  （框架原廠發布）。第三方權重（ParsaVictor YOLO26s 等）已下載到 `data/raw/parsa_weights/`（git 忽略，SHA-256 見
  TRAINING_REPORT.md），但**未載入**：自動權限檢查擋下了這一步，需使用者明確同意後才在隔離環境評估；
  更安全的做法是請作者提供 ONNX / safetensors。
* Ultralytics（YOLOv5 / v8 / 11 / 26）為 **AGPL-3.0**：用它訓練出的權重與包含它的服務，若對外提供需開源或購買 Ultralytics Enterprise License。
  RDK Model Zoo 本身是 Apache-2.0，但不改變 Ultralytics 權重的授權。替代：FCOS（Model Zoo 有）、YOLOX / RT-DETR / D-FINE（Apache-2.0，
  但 Model Zoo 無現成 X5 範例，需自行驗證 hb_mapper 算子支援）。詳見 MODEL_SELECTION.md §授權。
* 資料授權：RF100 CC BY 4.0（需標註出處）；ParsaVictor 資料「研究 / 內部工程」用途，**商用前必須聯絡作者或改用自建資料**。

## 7. 本環境的存取限制（實測）

| 主機 | 狀態 |
|---|---|
| pypi.org、github.com（clone / release asset / raw） | 可達 |
| huggingface.co（及 `us.aws.cdn.hf.co` 等 CDN） | 使用者批准後在專用雲端環境 `piper-pcb-probe (HF datasets)` 開放 |
| universe.roboflow.com、api.roboflow.com、kaggle.com、zenodo.org、data.mendeley.com、trust-hub.org、arxiv.org、ieeexplore | **不可達**（網路策略） |
| amazon S3（VisA） | 可達（未下載） |
