"""針對實際檢測環境的資料增強（純 OpenCV / numpy，框與關鍵點同步變換）。

模擬：光照變化、金屬反光（鏡面高光）、陰影（探針 / 機械臂遮光）、PCB 旋轉、相機傾斜（透視）、
     影像模糊（失焦 / 運動）、局部遮擋（探針、線材）、不同 PCB 阻焊顏色、感測器雜訊、JPEG 壓縮。

兩種用途：
  1. 離線擴增訓練集（`augment_sample`，可與 Ultralytics 線上增強疊加）；
  2. 「強健性測試集」：對真實測試集套用單一擾動，量化每種擾動造成的 mAP 下降（`make_robustness_sets`）。
     強健性測試集仍是「真實影像 + 人為擾動」，報告時要標明，不等同新的實拍資料。
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from .records import Ann, Sample


# ------------------------------------------------------------------ 幾何（同步變換標註）
def _transform_anns(anns: list[Ann], M: np.ndarray, w: int, h: int, min_keep: float = 0.4) -> list[Ann]:
    """以 3x3 矩陣變換框（取四角外接矩形）與關鍵點；裁切到影像內，可見比例 < min_keep 的框丟棄。"""
    out = []
    for a in anns:
        x0, y0, x1, y1 = a.bbox
        pts = np.array([[x0, y0, 1], [x1, y0, 1], [x1, y1, 1], [x0, y1, 1]], float) @ M.T
        pts = pts[:, :2] / pts[:, 2:3]
        nx0, ny0 = pts.min(0)
        nx1, ny1 = pts.max(0)
        area = max((nx1 - nx0) * (ny1 - ny0), 1e-9)
        cx0, cy0, cx1, cy1 = max(nx0, 0), max(ny0, 0), min(nx1, w), min(ny1, h)
        if cx1 <= cx0 or cy1 <= cy0 or (cx1 - cx0) * (cy1 - cy0) / area < min_keep:
            continue
        kps = None
        if a.keypoints:
            kps = []
            for x, y, v in a.keypoints:
                if not v:
                    kps.append((0.0, 0.0, 0))
                    continue
                q = M @ np.array([x, y, 1.0])
                qx, qy = q[0] / q[2], q[1] / q[2]
                kps.append((qx, qy, v) if 0 <= qx < w and 0 <= qy < h else (0.0, 0.0, 0))
        out.append(Ann(a.cls, (cx0, cy0, cx1, cy1), kps, dict(a.attrs)))
    return out


def rotate(img, anns, deg: float):
    import cv2

    h, w = img.shape[:2]
    M = np.vstack([cv2.getRotationMatrix2D((w / 2, h / 2), deg, 1.0), [0, 0, 1]])
    return cv2.warpAffine(img, M[:2], (w, h), borderMode=cv2.BORDER_REFLECT_101), _transform_anns(anns, M, w, h)


def tilt(img, anns, max_shift: float, rng: np.random.Generator):
    """相機傾斜：四角隨機內縮 / 外移 max_shift（影像寬比例）→ 透視變換。"""
    import cv2

    h, w = img.shape[:2]
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    d = rng.uniform(-max_shift, max_shift, (4, 2)) * np.array([w, h])
    dst = (src + d).astype(np.float32)
    M = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(img, M, (w, h), borderMode=cv2.BORDER_REFLECT_101), _transform_anns(anns, M, w, h)


# ------------------------------------------------------------------ 光度（不動標註）
def lighting(img, gain: float, gamma: float):
    lut = np.clip(((np.arange(256) / 255.0) ** gamma) * 255 * gain, 0, 255).astype(np.uint8)
    return lut[img]


def specular(img, rng: np.random.Generator, n: int = 3, strength: float = 0.9):
    """金屬反光：數個高斯橢圓高光，中心飽和接近白色。"""
    h, w = img.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    mask = np.zeros((h, w), np.float32)
    for _ in range(n):
        cx, cy = rng.uniform(0, w), rng.uniform(0, h)
        sx, sy = rng.uniform(0.02, 0.12) * w, rng.uniform(0.01, 0.06) * h
        th = rng.uniform(0, math.pi)
        dx, dy = xx - cx, yy - cy
        u = dx * math.cos(th) + dy * math.sin(th)
        v = -dx * math.sin(th) + dy * math.cos(th)
        mask = np.maximum(mask, np.exp(-(u ** 2 / (2 * sx ** 2) + v ** 2 / (2 * sy ** 2))))
    mask = (mask * strength)[..., None]
    return np.clip(img * (1 - mask) + 255 * mask, 0, 255).astype(np.uint8)


def shadow(img, rng: np.random.Generator, darkness: float = 0.5):
    """多邊形軟陰影（模擬探針 / 機械臂 / 夾具遮光）。"""
    import cv2

    h, w = img.shape[:2]
    pts = np.stack([rng.uniform(-0.2, 1.2, 5) * w, rng.uniform(-0.2, 1.2, 5) * h], 1).astype(np.int32)
    m = np.zeros((h, w), np.float32)
    cv2.fillPoly(m, [cv2.convexHull(pts)], 1.0)
    k = int(max(h, w) * 0.05) | 1
    m = cv2.GaussianBlur(m, (k, k), 0)[..., None]
    return np.clip(img * (1 - m * darkness), 0, 255).astype(np.uint8)


def blur(img, kind: str, k: int):
    import cv2

    k = max(3, k | 1)
    if kind == "motion":
        ker = np.zeros((k, k), np.float32)
        ker[k // 2, :] = 1.0 / k
        return cv2.filter2D(img, -1, ker)
    return cv2.GaussianBlur(img, (k, k), 0)


def occlude(img, anns, rng: np.random.Generator, n: int = 2, max_frac: float = 0.15):
    """局部遮擋：細長深色條（探針桿 / 線材）。被遮住 > 60% 的目標標記 attrs['occluded']=1（不刪除，保留真值）。"""
    import cv2

    h, w = img.shape[:2]
    out = img.copy()
    occ = np.zeros((h, w), np.uint8)
    for _ in range(n):
        L = rng.uniform(0.3, 1.0) * max(h, w)
        t = rng.uniform(0.01, max_frac) * min(h, w)
        cx, cy, th = rng.uniform(0, w), rng.uniform(0, h), rng.uniform(0, 180)
        box = cv2.boxPoints(((cx, cy), (L, t), th)).astype(np.int32)
        col = [int(c) for c in rng.integers(20, 90, 3)]
        cv2.fillPoly(out, [box], col)
        cv2.fillPoly(occ, [box], 1)
    for a in anns:
        x0, y0, x1, y1 = (int(v) for v in a.bbox)
        reg = occ[max(y0, 0):max(y1, 1), max(x0, 0):max(x1, 1)]
        if reg.size and reg.mean() > 0.6:
            a.attrs["occluded"] = 1
    return out, anns


def recolor_soldermask(img, target: str):
    """把綠色阻焊大致換成其他顏色（藍 / 黑 / 紅 / 白 / 紫）；只改「綠色系、中低亮度」像素，盡量不動銅與絲印。"""
    import cv2

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).astype(np.int16)
    hch, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    m = (hch > 35) & (hch < 95) & (s > 50) & (v < 230)
    tgt = {"blue": (110, None, None), "red": (175, None, None), "purple": (140, None, None),
           "black": (None, 40, 0.35), "white": (None, 20, 2.2)}[target]
    if tgt[0] is not None:
        hsv[..., 0] = np.where(m, tgt[0], hch)
    if tgt[1] is not None:
        hsv[..., 1] = np.where(m, tgt[1], s)
        hsv[..., 2] = np.where(m, np.clip(v * tgt[2], 0, 255), v)
    return cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)


def noise_jpeg(img, sigma: float, quality: int):
    import cv2

    rng = np.random.default_rng(0)
    n = np.clip(img + rng.normal(0, sigma, img.shape), 0, 255).astype(np.uint8)
    ok, enc = cv2.imencode(".jpg", n, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


# ------------------------------------------------------------------ 組合
PERTURBATIONS = {
    "dark": lambda img, anns, rng: (lighting(img, 0.55, 1.3), anns),
    "bright": lambda img, anns, rng: (lighting(img, 1.35, 0.8), anns),
    "glare": lambda img, anns, rng: (specular(img, rng), anns),
    "shadow": lambda img, anns, rng: (shadow(img, rng), anns),
    "rotate30": lambda img, anns, rng: rotate(img, anns, 30.0),
    "tilt": lambda img, anns, rng: tilt(img, anns, 0.06, rng),
    "defocus": lambda img, anns, rng: (blur(img, "gauss", 5), anns),
    "motion": lambda img, anns, rng: (blur(img, "motion", 7), anns),
    "occlusion": lambda img, anns, rng: occlude(img, anns, rng),
    "blue_mask": lambda img, anns, rng: (recolor_soldermask(img, "blue"), anns),
    "black_mask": lambda img, anns, rng: (recolor_soldermask(img, "black"), anns),
    "noise_jpeg": lambda img, anns, rng: (noise_jpeg(img, 8.0, 60), anns),
}


def augment_sample(s: Sample, out_path: Path, ops: list[str], seed: int = 0) -> Sample:
    import cv2

    rng = np.random.default_rng(seed)
    img = cv2.imread(str(s.path))
    anns = [Ann(a.cls, a.bbox, list(a.keypoints) if a.keypoints else None, dict(a.attrs)) for a in s.anns]
    for op in ops:
        img, anns = PERTURBATIONS[op](img, anns, rng)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    return Sample(out_path, img.shape[1], img.shape[0], anns, s.group, s.source, s.split, s.synthetic,
                  dict(s.meta, augment=ops, augment_seed=seed))


def make_robustness_sets(data_yaml: Path, split: str = "test", ops: list[str] | None = None, seed: int = 0) -> list[Path]:
    """對 split 的每張影像套用單一擾動，產生 <root>/robust/<op>/{images,labels}/<split> 與 data.yaml。"""
    import yaml

    from .formats import read_yolo_dir, write_data_yaml, write_yolo_label

    d = yaml.safe_load(Path(data_yaml).read_text())
    names = [d["names"][i] for i in sorted(d["names"])]
    root = Path(d["path"])
    ss = read_yolo_dir(root / d[split], names)
    outs = []
    for op in ops or list(PERTURBATIONS):
        r = root / "robust" / op
        for i, s in enumerate(ss):
            t = augment_sample(s, r / "images" / split / Path(s.path).name, [op], seed + i)
            write_yolo_label(t, r / "labels" / split / (Path(s.path).stem + ".txt"), names)
        write_data_yaml(r / "data.yaml", r, names, splits=(split,), extra={"train": f"images/{split}", "val": f"images/{split}", "robustness_op": op})   # train 只為滿足 Ultralytics 格式，不用於訓練
        outs.append(r / "data.yaml")
    return outs


def main(argv=None):
    ap = argparse.ArgumentParser(description="產生強健性測試集（每種擾動一份）")
    ap.add_argument("data_yaml")
    ap.add_argument("--split", default="test")
    ap.add_argument("--ops", nargs="*", default=None, help=f"可選：{' '.join(PERTURBATIONS)}")
    a = ap.parse_args(argv)
    for p in make_robustness_sets(Path(a.data_yaml), a.split, a.ops):
        print(p)


if __name__ == "__main__":
    main()
