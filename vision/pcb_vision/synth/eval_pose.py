"""合成測試集上比較兩條 L3 路線：YOLO-Pose 關鍵點 vs OpenCV 精定位（同一批影像、同一套指標）。

指標與 eval_refine 相同：引腳召回（橫向 < 0.4 pitch 且縱向 < 0.5 mm 視為命中）、誤檢、橫向 / 縱向誤差（px、mm）。
ROI：OpenCV 用真值本體框 ±10 % 抖動；Pose 用整張 ROI 影像推理。全部是合成資料。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from ..refine.pins import refine_pins
from .eval_refine import LEAD_TYPE


def _score(pred_contacts: list[tuple[float, float]], meta: dict) -> dict:
    pitch_px = meta["pitch_mm"] * meta["px_per_mm"]
    used, lat, lon, hit = set(), [], [], 0
    for g in meta["leads"]:
        gc = np.array(g["contact"])
        ax = np.array(g["tip"]) - np.array(g["root"])
        ax /= np.linalg.norm(ax) + 1e-12
        best, bd = None, 1e9
        for k, p in enumerate(pred_contacts):
            if k in used:
                continue
            e = np.array(p) - gc
            la, lo = abs(e[0] * -ax[1] + e[1] * ax[0]), abs(e @ ax)
            if la < 0.4 * pitch_px and lo < 0.5 * meta["px_per_mm"] and la < bd:
                best, bd = k, la
        if best is not None:
            used.add(best)
            hit += 1
            e = np.array(pred_contacts[best]) - gc
            lat.append(abs(e[0] * -ax[1] + e[1] * ax[0]) / meta["px_per_mm"])
            lon.append(abs(e @ ax) / meta["px_per_mm"])
    return {"n_gt": len(meta["leads"]), "hit": hit, "false": len(pred_contacts) - len(used), "lat_mm": lat, "lon_mm": lon}


def run(weights: Path, data_root: Path = Path("data/built/synth_pins"), split: str = "test", conf: float = 0.25,
        seed: int = 0) -> dict:
    import cv2
    from ultralytics import YOLO

    rng = np.random.default_rng(seed)
    m = YOLO(str(weights))
    agg = {"pose": {}, "opencv": {}}
    for gp in sorted((data_root / "gt" / split).glob("*.json")):
        meta = json.loads(gp.read_text())
        img = cv2.imread(str(data_root / "images" / split / (gp.stem + ".png")))
        pkg = meta["package"]
        r = m.predict(img, imgsz=img.shape[0], conf=conf, verbose=False)[0]
        kp = r.keypoints.xy.cpu().numpy() if r.keypoints is not None else np.zeros((0, 2, 2))
        pose_c = [tuple(k[0]) for k in kp]
        bx0, by0, bx1, by1 = meta["body_bbox"]
        w, h = bx1 - bx0, by1 - by0
        j = rng.uniform(-0.1, 0.1, 4) * np.array([w, h, w, h])
        roi = (bx0 + j[0] - 0.05 * w, by0 + j[1] - 0.05 * h, bx1 + j[2] + 0.05 * w, by1 + j[3] + 0.05 * h)
        rr = refine_pins(img, roi, LEAD_TYPE[pkg])
        cv_c = [l.contact_xy for l in rr.leads]
        for name, pc in (("pose", pose_c), ("opencv", cv_c)):
            s = _score(pc, meta)
            a = agg[name].setdefault(pkg, {"n_gt": 0, "hit": 0, "false": 0, "lat_mm": [], "lon_mm": [], "images": 0})
            a["images"] += 1
            for k in ("n_gt", "hit", "false"):
                a[k] += s[k]
            a["lat_mm"] += s["lat_mm"]
            a["lon_mm"] += s["lon_mm"]
    out = {"synthetic": True, "split": split, "weights": str(weights), "conf": conf, "methods": {}}
    for name, d in agg.items():
        out["methods"][name] = {}
        for pkg, a in d.items():
            q = lambda v, p: round(float(np.percentile(v, p)), 4) if v else None  # noqa: E731
            out["methods"][name][pkg] = {"images": a["images"], "recall": round(a["hit"] / a["n_gt"], 3) if a["n_gt"] else None,
                                         "false_per_img": round(a["false"] / a["images"], 2),
                                         "lat_mm_median": q(a["lat_mm"], 50), "lat_mm_p95": q(a["lat_mm"], 95),
                                         "lon_mm_median": q(a["lon_mm"], 50), "lon_mm_p95": q(a["lon_mm"], 95)}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="合成資料：YOLO-Pose vs OpenCV 引腳定位")
    ap.add_argument("weights")
    ap.add_argument("--data", default="data/built/synth_pins")
    ap.add_argument("--split", default="test")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    r = run(Path(a.weights), Path(a.data), a.split)
    s = json.dumps(r, indent=2, ensure_ascii=False)
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(s)
    print(s)


if __name__ == "__main__":
    main()
