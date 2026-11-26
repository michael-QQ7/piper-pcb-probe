"""模型匯出。

* ONNX（opset 11、固定輸入尺寸、batch 1）：RDK X5 OpenExplore（hb_mapper）與 RDK Model Zoo 的轉換流程都從 ONNX 起步。
  注意：RDK Model Zoo 對 Ultralytics YOLO 要求「BPU 友善」的輸出頭（拆分 bbox / cls 分支、去掉 DFL 後處理等），
  需用 Model Zoo `samples/vision/ultralytics_yolo/conversion/` 的匯出腳本重新匯出；本函式產生的是標準 ONNX，
  用於 onnxruntime 精度 / 速度比對與作為轉換起點，**不是**可直接上 BPU 的 .bin。見 docs/MODEL_SELECTION.md §RDK。
"""

from __future__ import annotations

import time
from pathlib import Path

from .data.records import file_sha256


def export_onnx(weights: Path, imgsz: int = 640, opset: int = 11, simplify: bool = True) -> dict:
    from ultralytics import YOLO

    m = YOLO(str(weights))
    t0 = time.time()
    out = m.export(format="onnx", imgsz=imgsz, opset=opset, simplify=simplify, dynamic=False, batch=1)
    p = Path(out)
    return {"onnx": str(p), "sha256": file_sha256(p), "size_mb": round(p.stat().st_size / 1e6, 2),
            "imgsz": imgsz, "opset": opset, "seconds": round(time.time() - t0, 1)}


def onnx_latency(onnx_path: Path, imgsz: int = 640, runs: int = 20, threads: int | None = None) -> dict:
    import numpy as np
    import onnxruntime as ort

    so = ort.SessionOptions()
    if threads:
        so.intra_op_num_threads = threads
    sess = ort.InferenceSession(str(onnx_path), so, providers=["CPUExecutionProvider"])
    name = sess.get_inputs()[0].name
    x = np.random.rand(1, 3, imgsz, imgsz).astype(np.float32)
    for _ in range(3):
        sess.run(None, {name: x})
    ts = []
    for _ in range(runs):
        t = time.perf_counter()
        sess.run(None, {name: x})
        ts.append((time.perf_counter() - t) * 1000)
    ts.sort()
    return {"median_ms": round(ts[len(ts) // 2], 2), "p90_ms": round(ts[int(len(ts) * 0.9)], 2), "runs": runs,
            "threads": threads, "provider": "CPUExecutionProvider"}
