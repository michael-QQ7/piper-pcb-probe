"""依 PCB 實體 / 板型 / 採集批次分組的 train / val / test 切分（預設 70/15/15）。

* 同一 group 的所有影像只會出現在同一個切分（防止相似影像洩漏到測試集）。
* 以「標註數」為權重做貪婪分配，並對稀有類別做分層：先把含稀有類別的群組平均分到各切分，
  使每個切分都盡量有每一類的樣本。
* 決定性：同樣的 seed 與輸入 → 同樣的切分；結果寫進 manifest 供重現。
"""

from __future__ import annotations

import collections
import random

from .records import Sample


def grouped_split(samples: list[Sample], ratios=(0.70, 0.15, 0.15), names=("train", "val", "test"),
                  seed: int = 0, weight: str = "images", stratify: str = "all") -> dict[str, list[Sample]]:
    """stratify："all" = 每個類別都盡量讓每個切分至少有一個含該類的群組（預設）；
    "rare" = 只對群組數 < 3×切分數 的類別這樣做（v0.1 行為，訓練 A 的資料集用它以便重現）。"""
    assert abs(sum(ratios) - 1.0) < 1e-6
    groups: dict[str, list[Sample]] = collections.defaultdict(list)
    for s in samples:
        groups[s.group or s.stem].append(s)

    def gweight(lst):
        return len(lst) if weight == "images" else sum(len(s.anns) for s in lst)

    cls_groups = collections.defaultdict(set)
    for g, lst in groups.items():
        for s in lst:
            for a in s.anns:
                cls_groups[a.cls].add(g)
    rng = random.Random(seed)
    keys = sorted(groups)
    rng.shuffle(keys)
    total = sum(gweight(groups[g]) for g in keys)
    target = [r * total for r in ratios]
    load = [0.0] * len(ratios)
    assign: dict[str, int] = {}

    # 1) 稀有類別優先：依該類群組數由少到多，把含此類的群組輪流放進「目前最缺」的切分
    for c in sorted(cls_groups, key=lambda c: len(cls_groups[c])):
        gs = [g for g in keys if g in cls_groups[c] and g not in assign]
        have = collections.Counter(assign[g] for g in cls_groups[c] if g in assign)
        for g in gs:
            if stratify == "all":
                if all(have[i] > 0 for i in range(len(ratios))):
                    break   # 每個切分都已涵蓋此類：其餘交給第 2 步
            elif len(cls_groups[c]) >= 3 * len(ratios):
                break   # rare 模式：不稀有的類別交給第 2 步
            k = min(range(len(ratios)), key=lambda i: (have[i] > 0, load[i] / max(target[i], 1e-9)))
            assign[g] = k
            have[k] += 1
            load[k] += gweight(groups[g])
    # 2) 其餘群組：大群組先放，放進「相對目標最缺」的切分
    rest = sorted((g for g in keys if g not in assign), key=lambda g: -gweight(groups[g]))
    for g in rest:
        k = min(range(len(ratios)), key=lambda i: load[i] / max(target[i], 1e-9))
        assign[g] = k
        load[k] += gweight(groups[g])
    out = {n: [] for n in names}
    for g, k in assign.items():
        for s in groups[g]:
            s.split = names[k]
            out[names[k]].append(s)
    return out


def check_no_leak(split: dict[str, list[Sample]]) -> list[str]:
    """回傳跨切分的 group（應為空）。"""
    seen = {}
    leaks = []
    for name, lst in split.items():
        for s in lst:
            g = s.group or s.stem
            if g in seen and seen[g] != name:
                leaks.append(g)
            seen.setdefault(g, name)
    return sorted(set(leaks))
