"""半自動標註：用現有模型對新影像做預標註，輸出 Label Studio 任務 JSON（含 predictions）與 COCO（給 CVAT 匯入）。

人工只需修正 / 補標；預標註一律標記 `model_version`，修正後的標註才可進入訓練集。
大圖自動走切片推理（與 infer/sliced.py 相同幾何）。

用法：
  python -m pcb_vision.data.preannotate <影像目錄> --weights runs/detect/<run>/weights/best.pt \
      --out data/annotate/batch_001 --board-id B001 --conf 0.25
"""

from __future__ import annotations

import argparse
import json
import uuid
from pathlib import Path

from .formats import IMG_EXTS, write_coco
from .records import Ann, Sample, image_size


def to_label_studio(samples: list[Sample], scores: list[list[float]], model_version: str, image_url_prefix: str,
                    from_name: str = "label", to_name: str = "image") -> list[dict]:
    tasks = []
    for s, sc in zip(samples, scores):
        res = []
        for a, p in zip(s.anns, sc):
            x0, y0, x1, y1 = a.bbox
            res.append({"id": uuid.uuid4().hex[:10], "type": "rectanglelabels", "from_name": from_name, "to_name": to_name,
                        "original_width": s.width, "original_height": s.height, "image_rotation": 0,
                        "value": {"x": 100 * x0 / s.width, "y": 100 * y0 / s.height, "width": 100 * (x1 - x0) / s.width,
                                  "height": 100 * (y1 - y0) / s.height, "rotation": 0, "rectanglelabels": [a.cls]},
                        "score": float(p)})
        tasks.append({"data": {"image": f"{image_url_prefix}{Path(s.path).name}", "board_id": s.group,
                               "capture_batch": s.meta.get("batch", "")},
                      "predictions": [{"model_version": model_version, "score": float(sum(sc) / len(sc)) if sc else 0.0,
                                       "result": res}]})
    return tasks


def preannotate(img_dir: Path, weights: Path, out: Path, board_id: str = "", batch: str = "", conf: float = 0.25,
                tile: int = 640, image_url_prefix: str = "/data/local-files/?d=") -> dict:
    import cv2
    from ultralytics import YOLO

    from ..infer.sliced import sliced_predict
    from .records import file_sha256

    m = YOLO(str(weights))
    names = [m.names[i] for i in sorted(m.names)]
    samples, scores = [], []
    for p in sorted(Path(img_dir).iterdir()):
        if p.suffix.lower() not in IMG_EXTS:
            continue
        img = cv2.imread(str(p))
        dets = sliced_predict(m, img, tile=tile, conf=conf)
        w, h = image_size(p)
        samples.append(Sample(p, w, h, [Ann(d.cls, d.xyxy, attrs={"pre": 1}) for d in dets], group=board_id or p.stem,
                              meta={"batch": batch}))
        scores.append([d.score for d in dets])
    out.mkdir(parents=True, exist_ok=True)
    mv = f"{Path(weights).name}@{file_sha256(Path(weights))[:12]}"
    (out / "label_studio_tasks.json").write_text(json.dumps(to_label_studio(samples, scores, mv, image_url_prefix), indent=1))
    write_coco(samples, out / "cvat_coco_preannotations.json", names)
    info = {"images": len(samples), "boxes": sum(len(s.anns) for s in samples), "model_version": mv, "conf": conf,
            "board_id": board_id, "batch": batch, "classes": names}
    (out / "PREANNOTATION.json").write_text(json.dumps(info, indent=2, ensure_ascii=False))
    return info


def main(argv=None):
    ap = argparse.ArgumentParser(description="模型預標註 → Label Studio / CVAT")
    ap.add_argument("img_dir")
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--board-id", default="")
    ap.add_argument("--batch", default="")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--tile", type=int, default=640)
    a = ap.parse_args(argv)
    print(json.dumps(preannotate(Path(a.img_dir), Path(a.weights), Path(a.out), a.board_id, a.batch, a.conf, a.tile),
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
