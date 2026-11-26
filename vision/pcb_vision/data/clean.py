"""類別映射與標註品質檢查。

remap：原始類別 → 統一類別；映射為 None 的類別被丟棄並計數；完全沒列在表上的類別也丟棄，但另外列出
       （避免新版資料偷偷多出類別時無聲地變成背景）。
qa   ：檢查並修正標註問題，回傳問題清單（不靜默吞掉）：
       越界（裁切到影像內）、零面積 / 負寬高（刪除）、極小框（< min_size px，標記）、
       重複框（同類 IoU > dup_iou，刪除較晚者）、極端長寬比（標記）、影像尺寸與檔案不符（標記）。
"""

from __future__ import annotations

import collections
from dataclasses import dataclass, field

import numpy as np

from .records import Ann, Sample


def remap(samples: list[Sample], class_map: dict[str, str | None]) -> dict:
    dropped = collections.Counter()
    unknown = collections.Counter()
    kept = collections.Counter()
    for s in samples:
        new = []
        for a in s.anns:
            if a.cls not in class_map:
                unknown[a.cls] += 1
                continue
            tgt = class_map[a.cls]
            if tgt is None:
                dropped[a.cls] += 1
                continue
            a.attrs.setdefault("orig_cls", a.cls)
            a.cls = tgt
            kept[tgt] += 1
            new.append(a)
        s.anns = new
    return {"kept": dict(kept), "dropped": dict(dropped), "unmapped": dict(unknown)}


def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a: (N,4) b: (M,4) xyxy → (N,M) IoU。"""
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)))
    x0 = np.maximum(a[:, None, 0], b[None, :, 0])
    y0 = np.maximum(a[:, None, 1], b[None, :, 1])
    x1 = np.minimum(a[:, None, 2], b[None, :, 2])
    y1 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    aa = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    ab = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(aa[:, None] + ab[None, :] - inter, 1e-9)


@dataclass
class QAConfig:
    min_size: float = 2.0          # 等效邊長 < min_size px → 標記 tiny（不刪）
    min_wh: float = 0.5            # 寬或高 < min_wh px → 刪除（退化框）
    dup_iou: float = 0.95          # 同類 IoU > dup_iou → 視為重複標註
    max_aspect: float = 25.0       # 長寬比 > max_aspect → 標記
    check_image_size: bool = False # 讀檔頭核對宣告尺寸（較慢）


@dataclass
class QAReport:
    issues: collections.Counter = field(default_factory=collections.Counter)
    examples: dict = field(default_factory=lambda: collections.defaultdict(list))

    def add(self, kind: str, where: str, n: int = 1):
        self.issues[kind] += n
        if len(self.examples[kind]) < 10:
            self.examples[kind].append(where)

    def as_dict(self) -> dict:
        return {"issues": dict(self.issues), "examples": {k: v for k, v in self.examples.items()}}


def qa_fix(samples: list[Sample], cfg: QAConfig | None = None) -> QAReport:
    cfg = cfg or QAConfig()
    rep = QAReport()
    for s in samples:
        name = s.stem
        if cfg.check_image_size:
            from .records import image_size

            try:
                w, h = image_size(s.path)
                if (w, h) != (s.width, s.height):
                    rep.add("image_size_mismatch", f"{name}: decl {s.width}x{s.height} file {w}x{h}")
                    s.width, s.height = w, h
            except OSError:
                rep.add("image_unreadable", name)
                s.anns = []
                continue
        if not s.anns:
            rep.add("no_annotations", name)
        keep: list[Ann] = []
        for a in s.anns:
            x0, y0, x1, y1 = a.bbox
            if x1 < x0:
                x0, x1 = x1, x0
            if y1 < y0:
                y0, y1 = y1, y0
            cx0, cy0 = min(max(x0, 0.0), s.width), min(max(y0, 0.0), s.height)
            cx1, cy1 = min(max(x1, 0.0), s.width), min(max(y1, 0.0), s.height)
            if (cx0, cy0, cx1, cy1) != (x0, y0, x1, y1):
                rep.add("clipped_out_of_bounds", f"{name}:{a.cls}")
            a.bbox = (cx0, cy0, cx1, cy1)
            if a.w < cfg.min_wh or a.h < cfg.min_wh:
                rep.add("removed_degenerate", f"{name}:{a.cls}")
                continue
            if a.size < cfg.min_size:
                rep.add("tiny_box", f"{name}:{a.cls}:{a.size:.1f}px")
            ar = max(a.w / a.h, a.h / a.w)
            if ar > cfg.max_aspect:
                rep.add("extreme_aspect", f"{name}:{a.cls}:{ar:.1f}")
            keep.append(a)
        # 同類重複框
        out: list[Ann] = []
        by_cls = collections.defaultdict(list)
        for a in keep:
            by_cls[a.cls].append(a)
        for c, lst in by_cls.items():
            boxes = np.array([a.bbox for a in lst], dtype=float)
            drop = set()
            if len(lst) > 1:
                m = iou_matrix(boxes, boxes)
                iu = np.triu_indices(len(lst), 1)
                for i, j in zip(*iu):
                    if m[i, j] > cfg.dup_iou and i not in drop:
                        drop.add(j)
            if drop:
                rep.add("removed_duplicate", f"{name}:{c}", len(drop))
            out.extend(a for k, a in enumerate(lst) if k not in drop)
        s.anns = out
    return rep
