"""影像去重：位元組完全相同（SHA-256）與近似重複（感知雜湊 dHash，Hamming 距離門檻）。

近似重複的兩張影像必須落在同一個切分：回傳 union-find 合併後的「重複群組」，
build 時把同群組的樣本 group 鍵合併，避免同一張圖的不同版本（例如 Roboflow 重複匯出）跨訓練 / 測試集。
"""

from __future__ import annotations

import collections
from pathlib import Path

import numpy as np

from .records import Sample, file_sha256


def dhash(path: Path, size: int = 16) -> int:
    """差分雜湊：灰階縮到 (size+1)×size，比較相鄰像素。旋轉 / 大幅裁切不敏感度有限，只用於近似重複。"""
    from PIL import Image

    with Image.open(path) as im:
        g = np.asarray(im.convert("L").resize((size + 1, size), Image.BILINEAR), dtype=np.int16)
    bits = (g[:, 1:] > g[:, :-1]).flatten()
    v = 0
    for b in bits:
        v = (v << 1) | int(b)
    return v


class _UF:
    def __init__(self, n):
        self.p = list(range(n))

    def find(self, i):
        while self.p[i] != i:
            self.p[i] = self.p[self.p[i]]
            i = self.p[i]
        return i

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def find_duplicates(samples: list[Sample], hamming: int = 6, hash_size: int = 16) -> dict:
    """回傳 {exact: [[idx...]], near: [[idx...]], cluster_of: [root idx per sample]}。"""
    n = len(samples)
    uf = _UF(n)
    by_sha = collections.defaultdict(list)
    hashes = []
    for i, s in enumerate(samples):
        by_sha[file_sha256(s.path)].append(i)
        hashes.append(dhash(s.path, hash_size))
    exact = [v for v in by_sha.values() if len(v) > 1]
    for grp in exact:
        for j in grp[1:]:
            uf.union(grp[0], j)
    # 近似重複：O(n^2) 位元比較（n ≤ 數萬可接受；更大時改 BK-tree / LSH）
    h = np.array([[(x >> k) & 1 for k in range(hash_size * hash_size)] for x in hashes], dtype=np.uint8)
    near_pairs = 0
    if n:
        packed = np.packbits(h, axis=1)
        for i in range(n):
            d = np.unpackbits(np.bitwise_xor(packed[i + 1:], packed[i]), axis=1).sum(1)
            for j in np.nonzero(d <= hamming)[0]:
                uf.union(i, i + 1 + int(j))
                near_pairs += 1
    clusters = collections.defaultdict(list)
    for i in range(n):
        clusters[uf.find(i)].append(i)
    near = [v for v in clusters.values() if len(v) > 1]
    return {"exact": exact, "near": near, "near_pairs": near_pairs,
            "cluster_of": [uf.find(i) for i in range(n)]}


def drop_exact_duplicates(samples: list[Sample], exact_groups: list[list[int]]) -> list[Sample]:
    """完全相同的檔案只保留第一份（標註取標註數較多者）。"""
    drop = set()
    for grp in exact_groups:
        best = max(grp, key=lambda i: len(samples[i].anns))
        drop.update(i for i in grp if i != best)
    return [s for i, s in enumerate(samples) if i not in drop]
