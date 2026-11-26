"""高解析度影像切片（訓練資料與推理共用同一套幾何）。

* tile_grid：給定影像尺寸、切片大小與重疊比例，回傳覆蓋整張影像的切片框（最後一列 / 行貼齊邊界）。
* tile_sample：把一張帶標註的影像切成多張，框依「保留比例」決定：
  與切片相交面積 / 原面積 ≥ min_visible 才保留，並裁切到切片內；被切斷的框標記 attrs["truncated"]=1。
"""

from __future__ import annotations

from pathlib import Path

from .records import Ann, Sample


def tile_grid(w: int, h: int, tile: int, overlap: float = 0.2) -> list[tuple[int, int, int, int]]:
    if w <= tile and h <= tile:
        return [(0, 0, w, h)]
    step = max(1, int(round(tile * (1.0 - overlap))))

    def starts(n):
        if n <= tile:
            return [0]
        s = list(range(0, n - tile, step))
        s.append(n - tile)
        return sorted(set(s))

    return [(x, y, min(x + tile, w), min(y + tile, h)) for y in starts(h) for x in starts(w)]


def clip_ann(a: Ann, box: tuple[int, int, int, int], min_visible: float) -> Ann | None:
    x0, y0, x1, y1 = a.bbox
    tx0, ty0, tx1, ty1 = box
    ix0, iy0, ix1, iy1 = max(x0, tx0), max(y0, ty0), min(x1, tx1), min(y1, ty1)
    if ix1 <= ix0 or iy1 <= iy0:
        return None
    vis = (ix1 - ix0) * (iy1 - iy0) / max(a.area, 1e-9)
    if vis < min_visible:
        return None
    attrs = dict(a.attrs)
    if vis < 0.999:
        attrs["truncated"] = 1
    kps = None
    if a.keypoints:
        kps = []
        for x, y, v in a.keypoints:
            inside = tx0 <= x < tx1 and ty0 <= y < ty1
            kps.append((x - tx0, y - ty0, v) if (v and inside) else (0.0, 0.0, 0))
    return Ann(a.cls, (ix0 - tx0, iy0 - ty0, ix1 - tx0, iy1 - ty0), kps, attrs)


def tile_sample(s: Sample, out_dir: Path, tile: int, overlap: float = 0.2, min_visible: float = 0.5,
                keep_empty: bool = False, quality: int = 95) -> list[Sample]:
    import cv2

    img = cv2.imread(str(s.path), cv2.IMREAD_COLOR)
    if img is None:
        raise OSError(f"讀不到影像：{s.path}")
    out = []
    out_dir.mkdir(parents=True, exist_ok=True)
    for (x0, y0, x1, y1) in tile_grid(s.width, s.height, tile, overlap):
        anns = [c for a in s.anns if (c := clip_ann(a, (x0, y0, x1, y1), min_visible)) is not None]
        if not anns and not keep_empty:
            continue
        p = out_dir / f"{s.stem}__x{x0}_y{y0}.jpg"
        cv2.imwrite(str(p), img[y0:y1, x0:x1], [cv2.IMWRITE_JPEG_QUALITY, quality])
        meta = dict(s.meta, tile_xyxy=[x0, y0, x1, y1], parent=str(s.path))
        out.append(Sample(p, x1 - x0, y1 - y0, anns, s.group, s.source, s.split, s.synthetic, meta))
    return out
