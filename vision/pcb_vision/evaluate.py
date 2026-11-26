"""自動化評估：Ultralytics 標準指標 + 依目標尺寸分箱的 COCO AP / AR（微小目標）+ 推理延遲。

尺寸分箱（面積，像素以「原圖」計）：tiny < 8²、small 8²–16²、medium 16²–32²、large ≥ 32²。
注意 COCO 的 small 是 < 32²；PCB 被動元件幾乎都落在 COCO-small，故再細分。

用法：python -m pcb_vision.evaluate runs/detect/<run>/weights/best.pt data/built/<ds>/data.yaml --split test
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import time
from pathlib import Path

import numpy as np
import yaml

AREA_BINS = {"all": [0, 1e10], "tiny<8": [0, 64], "small8-16": [64, 256], "medium16-32": [256, 1024], "large>=32": [1024, 1e10]}


def _coco_size_eval(gt_json: Path, dets: list[dict], max_det: int) -> dict:
    from pycocotools.coco import COCO
    from pycocotools.cocoeval import COCOeval

    with contextlib.redirect_stdout(io.StringIO()):
        gt = COCO(str(gt_json))
        if not dets:
            return {}
        dt = gt.loadRes(dets)
        ev = COCOeval(gt, dt, "bbox")
        ev.params.areaRng = list(AREA_BINS.values())
        ev.params.areaRngLbl = list(AREA_BINS.keys())
        ev.params.maxDets = [10, 100, max_det]
        ev.evaluate()
        ev.accumulate()
    prec = ev.eval["precision"]   # [T, R, K, A, M]
    rec = ev.eval["recall"]       # [T, K, A, M]
    out = {}
    cat_ids = ev.params.catIds
    names = {c["id"]: c["name"] for c in gt.loadCats(cat_ids)}
    n_gt = {lbl: 0 for lbl in AREA_BINS}
    for a in gt.dataset["annotations"]:
        for lbl, (lo, hi) in AREA_BINS.items():
            if lo <= a["area"] < hi:
                n_gt[lbl] += 1
    for ai, lbl in enumerate(AREA_BINS):
        p = prec[:, :, :, ai, -1]
        p50 = prec[0, :, :, ai, -1]
        r = rec[:, :, ai, -1]
        out[lbl] = {
            "n_gt": n_gt[lbl],
            "AP50-95": float(np.mean(p[p > -1])) if (p > -1).any() else None,
            "AP50": float(np.mean(p50[p50 > -1])) if (p50 > -1).any() else None,
            "AR50-95": float(np.mean(r[r > -1])) if (r > -1).any() else None,
        }
        per = {}
        for ki, cid in enumerate(cat_ids):
            pk = prec[0, :, ki, ai, -1]
            if (pk > -1).any():
                per[names[cid]] = round(float(np.mean(pk[pk > -1])), 4)
        out[lbl]["AP50_per_class"] = per
    return out


def evaluate(weights: Path, data_yaml: str | Path, split: str = "test", imgsz: int = 640, task: str = "detect",
             out_dir: Path | None = None, max_det: int = 1000, conf: float = 0.001, iou: float = 0.7,
             batch: int = 4, device: str | None = None, single_cls: bool = False) -> dict:
    from ultralytics import YOLO

    from .env import pick_device

    device = device or pick_device()
    weights = Path(weights)
    data_yaml = Path(data_yaml)
    out_dir = Path(out_dir) if out_dir else weights.parent.parent / f"eval_{split}"
    m = YOLO(str(weights))
    t0 = time.time()
    r = m.val(data=str(data_yaml), split=split, imgsz=imgsz, batch=batch, conf=conf, iou=iou, max_det=max_det,
              device=device, plots=True, project=str(out_dir.parent), name=out_dir.name, exist_ok=True, verbose=False,
              single_cls=single_cls)
    res = {"weights": str(weights), "split": split, "imgsz": imgsz, "max_det": max_det, "conf": conf, "iou": iou,
           "device": device, "seconds": round(time.time() - t0, 1), "speed_ms_per_img": r.speed}
    names = m.names
    if task == "detect":
        b = r.box
        res["overall"] = {"P": float(b.mp), "R": float(b.mr), "mAP50": float(b.map50), "mAP50-95": float(b.map)}
        res["per_class"] = {names[int(c)]: {"P": float(b.p[i]), "R": float(b.r[i]), "AP50": float(b.ap50[i]),
                                            "AP50-95": float(b.ap[i])} for i, c in enumerate(b.ap_class_index)}
        # 尺寸分箱（需要 build 產生的 COCO 標註）
        ds = yaml.safe_load(data_yaml.read_text())
        root = Path(ds["path"])
        gt_json = root / "annotations" / f"{split}.json"
        if gt_json.exists() and not single_cls:
            gt = json.loads(gt_json.read_text())
            id_of = {im["file_name"]: im["id"] for im in gt["images"]}
            dets = []
            for fn, iid in id_of.items():
                for pr in m.predict(str(root / fn), imgsz=imgsz, conf=conf, iou=iou, max_det=max_det, device=device,
                                    verbose=False, stream=True):
                    xyxy = pr.boxes.xyxy.cpu().numpy()
                    for (x0, y0, x1, y1), c, s in zip(xyxy, pr.boxes.cls.cpu().numpy(), pr.boxes.conf.cpu().numpy()):
                        dets.append({"image_id": iid, "category_id": int(c), "bbox": [float(x0), float(y0),
                                     float(x1 - x0), float(y1 - y0)], "score": float(s)})
            res["coco_size_bins"] = _coco_size_eval(gt_json, dets, max_det)
    elif task == "pose":
        res["overall"] = {"box_mAP50": float(r.box.map50), "box_mAP50-95": float(r.box.map),
                          "pose_mAP50": float(r.pose.map50), "pose_mAP50-95": float(r.pose.map)}
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "metrics.json").write_text(json.dumps(res, indent=2, ensure_ascii=False, default=float))
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description="評估 YOLO 模型（含微小目標分箱）")
    ap.add_argument("weights")
    ap.add_argument("data")
    ap.add_argument("--split", default="test")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--task", default="detect")
    ap.add_argument("--max-det", type=int, default=1000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--single-cls", action="store_true", help="所有類別視為一類（評估 1 類定位器）")
    a = ap.parse_args(argv)
    res = evaluate(Path(a.weights), a.data, a.split, a.imgsz, a.task, Path(a.out) if a.out else None, a.max_det,
                   single_cls=a.single_cls)
    print(json.dumps({k: res[k] for k in ("overall", "coco_size_bins") if k in res}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
