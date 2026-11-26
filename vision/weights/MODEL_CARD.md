# 權重卡（pcb_vision v0.1，實驗用）

> 只用於研究 / 離線驗證；**沒有真機、沒有 RDK 板端、沒有自建真實測試集驗證**。授權：Ultralytics AGPL-3.0 衍生物。

| 檔案 | SHA-256 | 架構 / 任務 | 起點權重 | 訓練資料 | 輸入 | 類別 | 主要結果（測試集） |
|---|---|---|---|---|---|---|---|
| `l1l3_rf100_yolo11n_640.pt`（5.5 MB） | `57985bf8d4aaa45295bf20f359b427a359b1febd2af7c0f93b8c5757e12dff14` | YOLO11n Detect | Ultralytics `yolo11n.pt`（COCO；SHA-256 `0ebbc80d…`） | `l1l3_rf100`（RF100 PCB，真實，CC BY 4.0；板級 70/15/15） | 640 | ic, resistor, capacitor, connector, test_point, other_component, pad, pin_group | mAP50 0.196 / mAP50-95 0.096；IC AP50 0.589、connector 0.436；tiny<8 px AP50 0.018 |
| `l3_synth_pins_yolo11n_pose_384.pt`（5.6 MB） | `cfa5f44b43e2071a5f8eec13f3585e3eac67eab0d8d65ec58cd87dbfc52f09c3` | YOLO11n-Pose（2 關鍵點：contact、tip） | Ultralytics `yolo11n-pose.pt`（COCO-Pose；SHA-256 `869e83fc…`） | `synth_pins`（**純合成**，800 張） | 384（IC ROI） | pin_lead | 合成測試 pose mAP50 0.965；**不代表真實精度** |

ONNX（opset 11、固定輸入、batch 1，可由 `.pt` 以 `pcb_vision.export.export_onnx` 重建，不入庫）：
`l1l3…` → `483254a440c7eefa2ce152cbb323de0573a570b39967ef1f88a06dbbf8deb322`（10.7 MB）；
`l3_synth…` → `3f2ee9c19eb76f99183a664c9c24ca5dee9d6e661658027162b325133f66e0ec`（10.8 MB）。
這是**標準** ONNX；上 RDK BPU 需用 Model Zoo 的 `export_monkey_patch.py` 重新匯出（docs/MODEL_SELECTION.md §4）。

使用限制：
* 框中心不可當接觸點（`interface.apply_contact_rules`）。
* `l1l3_rf100` 的 `pin_group` / `pad` 是 RF100 的「整組排針 / 成對空焊盤」語意，只能當 ROI。
* 第三方權重（ParsaVictor YOLO26s）**未包含、未載入**（pickle 安全考量，見 docs/RESEARCH.md §6）。
