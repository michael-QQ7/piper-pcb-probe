"""資料集 / 預測可視化：在影像上畫框、類別、關鍵點，並輸出拼貼圖（抽查標註品質用）。"""

from __future__ import annotations

import argparse
import random
from pathlib import Path

import numpy as np

from .records import Ann, Sample

PALETTE = [(56, 56, 255), (151, 157, 255), (31, 112, 255), (29, 178, 255), (49, 210, 207), (10, 249, 72),
           (23, 204, 146), (134, 219, 61), (52, 147, 26), (187, 212, 0), (168, 153, 44), (255, 194, 0),
           (147, 69, 52), (255, 115, 100), (236, 24, 0), (255, 56, 132)]


def color_for(name: str, names: list[str] | None = None) -> tuple[int, int, int]:
    i = names.index(name) if names and name in names else abs(hash(name)) % len(PALETTE)
    return PALETTE[i % len(PALETTE)]


def draw(img: np.ndarray, anns: list[Ann], names: list[str] | None = None, label: bool = True,
         thickness: int = 1, scores: list[float] | None = None) -> np.ndarray:
    import cv2

    out = img.copy()
    for k, a in enumerate(anns):
        c = color_for(a.cls, names)
        x0, y0, x1, y1 = (int(round(v)) for v in a.bbox)
        cv2.rectangle(out, (x0, y0), (x1, y1), c, thickness)
        if label and (x1 - x0) > 12:
            t = a.cls + (f" {scores[k]:.2f}" if scores else "")
            cv2.putText(out, t, (x0, max(y0 - 2, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.3, c, 1, cv2.LINE_AA)
        for x, y, v in a.keypoints or []:
            if v:
                cv2.circle(out, (int(round(x)), int(round(y))), 2, (0, 0, 255) if v == 2 else (0, 255, 255), -1)
    return out


def mosaic(samples: list[Sample], out_path: Path, names: list[str] | None = None, cols: int = 4, cell: int = 480,
           seed: int = 0, n: int = 16) -> Path:
    import cv2

    rng = random.Random(seed)
    pick = rng.sample(samples, min(n, len(samples)))
    rows = (len(pick) + cols - 1) // cols
    canvas = np.full((rows * cell, cols * cell, 3), 40, np.uint8)
    for i, s in enumerate(pick):
        img = cv2.imread(str(s.path))
        if img is None:
            continue
        img = draw(img, s.anns, names)
        sc = cell / max(img.shape[:2])
        img = cv2.resize(img, (int(img.shape[1] * sc), int(img.shape[0] * sc)), interpolation=cv2.INTER_AREA)
        r, c = divmod(i, cols)
        canvas[r * cell:r * cell + img.shape[0], c * cell:c * cell + img.shape[1]] = img
        cv2.putText(canvas, s.group[:40], (c * cell + 4, r * cell + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), canvas)
    return out_path


def main(argv=None):
    import yaml

    from .formats import read_yolo_dir

    ap = argparse.ArgumentParser(description="資料集抽查拼貼圖")
    ap.add_argument("data_yaml")
    ap.add_argument("--split", default="train")
    ap.add_argument("--out", default=None)
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--crop", default=None, help="只畫某類別附近的裁切，例如 pin_lead")
    a = ap.parse_args(argv)
    d = yaml.safe_load(Path(a.data_yaml).read_text())
    names = [d["names"][i] for i in sorted(d["names"])]
    kpt = d.get("kpt_shape", [0])[0]
    ss = read_yolo_dir(Path(d["path"]) / d[a.split], names, kpt)
    if a.crop:
        ss = crop_class(ss, a.crop, Path(d["path"]) / "_viz_crops")
    out = Path(a.out) if a.out else Path(d["path"]) / f"viz_{a.split}{'_' + a.crop if a.crop else ''}.jpg"
    print(mosaic(ss, out, names, n=a.n))


def crop_class(samples: list[Sample], cls: str, tmp: Path, pad: float = 1.5, max_n: int = 64) -> list[Sample]:
    """把指定類別的目標（含周圍 pad 倍範圍）裁成小圖，方便看微小目標的標註定義。"""
    import cv2

    tmp.mkdir(parents=True, exist_ok=True)
    out = []
    for s in samples:
        tg = [a for a in s.anns if a.cls == cls]
        if not tg:
            continue
        img = cv2.imread(str(s.path))
        for k, a in enumerate(tg[:4]):
            cx, cy = (a.bbox[0] + a.bbox[2]) / 2, (a.bbox[1] + a.bbox[3]) / 2
            half = max(a.w, a.h) * pad / 2 + 8
            x0, y0 = int(max(cx - half, 0)), int(max(cy - half, 0))
            x1, y1 = int(min(cx + half, s.width)), int(min(cy + half, s.height))
            p = tmp / f"{s.stem}_{cls}_{k}.jpg"
            cv2.imwrite(str(p), img[y0:y1, x0:x1])
            sub = []
            for b in s.anns:
                bx0, by0, bx1, by1 = b.bbox
                if bx1 > x0 and bx0 < x1 and by1 > y0 and by0 < y1:
                    sub.append(Ann(b.cls, (bx0 - x0, by0 - y0, bx1 - x0, by1 - y0)))
            out.append(Sample(p, x1 - x0, y1 - y0, sub, s.group))
            if len(out) >= max_n:
                return out
    return out


if __name__ == "__main__":
    main()
