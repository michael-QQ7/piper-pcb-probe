"""切片推理（SAHI 式，不依賴 sahi 套件，避免額外授權 / 版本問題）。

高解析度整板影像（例如 4000×3000）直接縮到 640 時，0402 元件只剩 1–2 px。做法：
  1. 以 tile×tile、重疊 overlap 切片，每片原解析度推理；
  2.（可選）整圖縮小推理一次，補回跨切片的大目標；
  3. 座標平移回原圖 → 丟掉「貼著切片內部邊界」的截斷框（另一片會有完整版本）→ 類別內 NMS 合併。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..data.tiling import tile_grid


@dataclass
class Det:
    cls: str
    score: float
    xyxy: tuple[float, float, float, float]
    source: str = "tile"     # tile / full

    @property
    def center(self) -> tuple[float, float]:
        x0, y0, x1, y1 = self.xyxy
        return ((x0 + x1) / 2, (y0 + y1) / 2)


def nms(dets: list[Det], iou: float = 0.5) -> list[Det]:
    import torch
    from torchvision.ops import batched_nms

    if not dets:
        return []
    names = sorted({d.cls for d in dets})
    b = torch.tensor([d.xyxy for d in dets], dtype=torch.float32)
    s = torch.tensor([d.score for d in dets], dtype=torch.float32)
    c = torch.tensor([names.index(d.cls) for d in dets])
    keep = batched_nms(b, s, c, iou).tolist()
    return [dets[i] for i in keep]


def _touches_inner_border(xyxy, tile_box, img_wh, tol: float = 2.0) -> bool:
    x0, y0, x1, y1 = xyxy
    tx0, ty0, tx1, ty1 = tile_box
    W, H = img_wh
    return ((x0 - tx0 < tol and tx0 > 0) or (tx1 - x1 < tol and tx1 < W) or
            (y0 - ty0 < tol and ty0 > 0) or (ty1 - y1 < tol and ty1 < H))


def sliced_predict(model, img: np.ndarray, tile: int = 640, overlap: float = 0.25, imgsz: int | None = None,
                   conf: float = 0.25, iou: float = 0.5, max_det: int = 1000, full_pass: bool = True,
                   device: str | None = None) -> list[Det]:
    """model：ultralytics.YOLO；img：BGR ndarray。回傳原圖座標的 Det 列表。"""
    H, W = img.shape[:2]
    imgsz = imgsz or tile
    boxes = tile_grid(W, H, tile, overlap)
    dets: list[Det] = []
    names = model.names
    crops = [img[y0:y1, x0:x1] for (x0, y0, x1, y1) in boxes]
    for (tb, crop) in zip(boxes, crops):
        r = model.predict(crop, imgsz=imgsz, conf=conf, iou=iou, max_det=max_det, device=device, verbose=False)[0]
        for (bx0, by0, bx1, by1), c, s in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
            xyxy = (bx0 + tb[0], by0 + tb[1], bx1 + tb[0], by1 + tb[1])
            if len(boxes) > 1 and _touches_inner_border(xyxy, tb, (W, H)):
                continue
            dets.append(Det(names[int(c)], float(s), tuple(float(v) for v in xyxy), "tile"))
    if full_pass and len(boxes) > 1:
        r = model.predict(img, imgsz=imgsz, conf=conf, iou=iou, max_det=max_det, device=device, verbose=False)[0]
        for xyxy, c, s in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
            # 整圖推理只採用「相對切片仍算大」的目標（> tile/4），小目標以切片結果為準
            if max(xyxy[2] - xyxy[0], xyxy[3] - xyxy[1]) > tile / 4:
                dets.append(Det(names[int(c)], float(s), tuple(float(v) for v in xyxy), "full"))
    return nms(dets, iou)
