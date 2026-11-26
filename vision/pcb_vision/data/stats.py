"""資料集統計：影像解析度、類別分布、微小目標尺寸分布、每張影像目標數。

尺寸分箱（等效邊長 sqrt(w*h)，以「訓練輸入解析度」下的像素計）：
  tiny < 8 px ｜ small 8–16 ｜ medium 16–32 ｜ normal 32–96 ｜ large ≥ 96
COCO 的 small/medium/large 以面積 32²/96² 為界；PCB 被動元件常落在 tiny，故多分一箱。
"""

from __future__ import annotations

import collections
import statistics

from .records import Sample

BINS = [(0, 8, "tiny<8"), (8, 16, "small8-16"), (16, 32, "medium16-32"), (32, 96, "normal32-96"), (96, 1e9, "large>=96")]


def size_bin(px: float) -> str:
    for lo, hi, name in BINS:
        if lo <= px < hi:
            return name
    return BINS[-1][2]


def dataset_stats(samples: list[Sample], train_imgsz: int | None = None) -> dict:
    """train_imgsz：若給定，尺寸以「長邊縮放到 train_imgsz」後的像素計（反映模型實際看到的大小）。"""
    res = collections.Counter()
    cls = collections.Counter()
    per_img = []
    sizes = collections.defaultdict(list)
    bins = collections.defaultdict(collections.Counter)
    groups = set()
    synth = 0
    for s in samples:
        res[f"{s.width}x{s.height}"] += 1
        per_img.append(len(s.anns))
        groups.add(s.group or s.stem)
        synth += int(s.synthetic)
        scale = (train_imgsz / max(s.width, s.height)) if train_imgsz else 1.0
        for a in s.anns:
            cls[a.cls] += 1
            px = a.size * scale
            sizes[a.cls].append(px)
            bins[a.cls][size_bin(px)] += 1
    size_summary = {}
    for c, v in sizes.items():
        v = sorted(v)
        size_summary[c] = {"n": len(v), "median_px": round(statistics.median(v), 2),
                           "p10_px": round(v[len(v) // 10], 2), "p90_px": round(v[(9 * len(v)) // 10], 2),
                           "bins": dict(bins[c])}
    return {
        "images": len(samples), "groups": len(groups), "synthetic_images": synth,
        "annotations": sum(cls.values()), "resolutions": dict(res.most_common(10)),
        "objects_per_image": {"mean": round(statistics.mean(per_img), 2) if per_img else 0,
                              "max": max(per_img) if per_img else 0},
        "classes": dict(cls.most_common()), "size_px": size_summary, "size_basis_imgsz": train_imgsz,
    }


def format_stats_md(name: str, st: dict) -> str:
    lines = [f"### {name}", "",
             f"影像 {st['images']}、群組（板）{st['groups']}、標註 {st['annotations']}、合成影像 {st['synthetic_images']}；"
             f"每張平均 {st['objects_per_image']['mean']} 個目標（最多 {st['objects_per_image']['max']}）。"
             f"尺寸以 {'原圖' if not st['size_basis_imgsz'] else '長邊縮放到 %d px' % st['size_basis_imgsz']} 計。", "",
             "| 類別 | 數量 | 中位邊長 px | p10 | p90 | tiny<8 | small8-16 | medium16-32 | normal32-96 | large>=96 |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for c, d in sorted(st["size_px"].items(), key=lambda kv: -kv[1]["n"]):
        b = d["bins"]
        lines.append(f"| {c} | {d['n']} | {d['median_px']} | {d['p10_px']} | {d['p90_px']} | "
                     + " | ".join(str(b.get(n, 0)) for _, _, n in BINS) + " |")
    return "\n".join(lines) + "\n"
