"""分層視覺管線：L1（切片偵測）→ IC ROI → L2（封裝 / 可接觸性）→ L3（OpenCV 精定位）→ 介面 JSON。

L2 目前沒有可用的封裝標註資料，先用「精定位結果 + 標定比例」的啟發式判斷（package_source = heuristic）；
有 KiCad footprint 名稱時（package_hints）以 KiCad 為準（package_source = kicad）。

用法（命令列）：
  python -m pcb_vision.infer.pipeline board.jpg --l1 runs/detect/<run>/weights/best.pt --out obs.json --viz viz.jpg
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from ..data.records import file_sha256
from ..interface import (Calibration, ContactCandidate, ContactRules, Detection, VisionObservation,
                         apply_contact_rules)
from ..refine.pads import refine_blob
from ..refine.pins import refine_pins
from .sliced import sliced_predict

PKG_ACCESS = {"dip": "direct", "soic": "direct", "ssop": "direct", "tssop": "direct", "qfp": "direct",
              "qfn": "partial", "sot": "direct", "bga": "none"}


def guess_package(res, m_per_px: float | None) -> tuple[str, str]:
    """回傳 (package, accessible)。沒有比例時只能分「2 邊 / 4 邊 / 無外露引腳」。"""
    sides = {l.side for l in res.leads}
    n = len(res.leads)
    if not res.leads:
        return "other_package", "unknown"        # 看不到引腳：可能是 BGA / QFN 被遮 / 誤檢 → 不可接觸
    pitch_px = float(np.median(list(res.pitch_px.values()))) if res.pitch_px else None
    pitch_mm = pitch_px * m_per_px * 1e3 if (pitch_px and m_per_px) else None
    lens = [l.length_px for l in res.leads]
    short = m_per_px and np.median(lens) * m_per_px * 1e3 < 0.35       # 外露長度 < 0.35 mm → 無引腳封裝
    if len(sides) >= 3:
        return ("qfn", "partial") if short else ("qfp", "direct")
    if n <= 6 and len(sides) == 2 and pitch_mm and pitch_mm > 0.85 and pitch_mm < 2.0:
        return "sot", "direct"
    if pitch_mm is None:
        return "other_package", "unknown"
    if pitch_mm > 2.0:
        return "dip", "direct"
    if pitch_mm > 1.0:
        return "soic", "direct"
    return ("tssop" if pitch_mm < 0.6 else "ssop"), "direct"


class Pipeline:
    def __init__(self, l1_weights: str | Path, tile: int = 640, overlap: float = 0.25, conf: float = 0.25,
                 imgsz: int | None = None, device: str | None = None, rules: ContactRules | None = None):
        from ultralytics import YOLO

        self.l1_path = Path(l1_weights)
        self.l1 = YOLO(str(l1_weights))
        self.tile, self.overlap, self.conf, self.imgsz, self.device = tile, overlap, conf, imgsz, device
        self.rules = rules or ContactRules()

    def run(self, img: np.ndarray, image_id: str = "image", calib: Calibration | None = None,
            package_hints: dict | None = None) -> VisionObservation:
        calib = calib or Calibration()
        H, W = img.shape[:2]
        obs = VisionObservation(image_id, [W, H], calib, models={"l1": {"file": self.l1_path.name,
                                                                         "sha256": file_sha256(self.l1_path)}})
        dets = sliced_predict(self.l1, img, self.tile, self.overlap, self.imgsz, self.conf, device=self.device)
        for k, d in enumerate(dets):
            det = Detection(f"d{k}", "L1", d.cls, d.score, list(d.xyxy), bbox_center_xy=list(d.center))
            obs.detections.append(det)
            if d.cls == "ic":
                res = refine_pins(img, d.xyxy)
                pkg, acc = guess_package(res, calib.m_per_px)
                src = "heuristic"
                if package_hints and det.id in package_hints:
                    pkg, src = package_hints[det.id], "kicad"
                    acc = PKG_ACCESS.get(pkg, "unknown")
                det.package, det.package_source, det.accessible = pkg, src, acc
                obs.detections.append(Detection(f"d{k}.pkg", "L2", pkg, d.score, list(d.xyxy), pkg, src, acc))
                for j, l in enumerate(res.leads):
                    c = ContactCandidate(f"d{k}.L{j}", det.id, "lead", list(l.contact_xy), l.lateral_std_px,
                                         "opencv_refine", res.ok, acc,
                                         quality={"side": l.side, "score": l.score, "pitch_cv": res.pitch_cv.get(l.side),
                                                  "width_px": l.width_px, "length_px": l.length_px},
                                         reasons=list(res.reasons))
                    obs.contacts.append(apply_contact_rules(c, calib, self.rules))
            elif d.cls in ("test_point", "pad", "fiducial"):
                b = refine_blob(img, d.xyxy, expect_round=d.cls != "pad")
                if b.center_xy is None:
                    continue
                xy = b.circle_xy if (d.cls != "pad" and b.circle_xy) else b.center_xy
                c = ContactCandidate(f"d{k}.c", det.id, d.cls, list(xy), b.center_std_px or 1.0, "opencv_refine", b.ok,
                                     "direct", quality={"circularity": b.circularity, "radius_px": b.radius_px},
                                     reasons=list(b.reasons))
                det.accessible = "direct"
                obs.contacts.append(apply_contact_rules(c, calib, self.rules))
        return obs


def draw_observation(img: np.ndarray, obs: VisionObservation) -> np.ndarray:
    import cv2

    from ..data.visualize import color_for

    out = img.copy()
    for d in obs.detections:
        if d.level != "L1":
            continue
        x0, y0, x1, y1 = (int(round(v)) for v in d.bbox_xyxy)
        cv2.rectangle(out, (x0, y0), (x1, y1), color_for(d.cls), 1)
        if d.package:
            cv2.putText(out, f"{d.package}/{d.accessible}", (x0, max(8, y0 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    for c in obs.contacts:
        col = (0, 255, 0) if c.usable_for_probe else ((0, 200, 255) if c.refine_ok else (0, 0, 255))
        cv2.drawMarker(out, (int(round(c.image_xy[0])), int(round(c.image_xy[1]))), col, cv2.MARKER_CROSS, 5, 1)
    return out


def main(argv=None):
    import cv2

    ap = argparse.ArgumentParser(description="分層視覺管線（L1 切片偵測 → L2 → L3 精定位）")
    ap.add_argument("image")
    ap.add_argument("--l1", required=True)
    ap.add_argument("--tile", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--calib", default=None, help="Calibration JSON（interface.Calibration 欄位）")
    ap.add_argument("--out", default=None)
    ap.add_argument("--viz", default=None)
    a = ap.parse_args(argv)
    img = cv2.imread(a.image)
    calib = Calibration(**json.loads(Path(a.calib).read_text())) if a.calib else None
    obs = Pipeline(a.l1, tile=a.tile, conf=a.conf).run(img, Path(a.image).name, calib)
    s = obs.to_json(indent=1)
    if a.out:
        Path(a.out).write_text(s)
    if a.viz:
        cv2.imwrite(a.viz, draw_observation(img, obs))
    n_use = sum(c.usable_for_probe for c in obs.contacts)
    print(f"detections={len([d for d in obs.detections if d.level == 'L1'])} contacts={len(obs.contacts)} usable={n_use}")


if __name__ == "__main__":
    main()
