"""資料集的內部表示（與任何標註格式無關）。

慣例：
  * bbox 一律用像素座標 (x0, y0, x1, y1)，原點在影像左上角、x 向右、y 向下，連續座標（像素中心在 +0.5）。
  * keypoints：[(x, y, v), ...]，v = 0 未標 / 1 遮擋 / 2 可見（COCO 慣例）。
  * group：用來做「同一實體不跨切分」的鍵（PCB 板號、板型或採集批次）。
  * synthetic：合成資料旗標，評估時必須與真實資料分開報告。
"""

from __future__ import annotations

import dataclasses
import hashlib
from pathlib import Path


@dataclasses.dataclass
class Ann:
    cls: str
    bbox: tuple[float, float, float, float]          # x0, y0, x1, y1（像素）
    keypoints: list[tuple[float, float, int]] | None = None
    attrs: dict = dataclasses.field(default_factory=dict)   # 例如 package、accessible、iscrowd

    @property
    def w(self) -> float:
        return self.bbox[2] - self.bbox[0]

    @property
    def h(self) -> float:
        return self.bbox[3] - self.bbox[1]

    @property
    def area(self) -> float:
        return max(self.w, 0.0) * max(self.h, 0.0)

    @property
    def size(self) -> float:
        """等效邊長 sqrt(w*h)，用於微小目標統計。"""
        return self.area ** 0.5


@dataclasses.dataclass
class Sample:
    path: Path
    width: int
    height: int
    anns: list[Ann]
    group: str = ""
    source: str = ""
    split: str = ""                     # 原始資料的切分（僅供參考；最終切分由 split.py 決定）
    synthetic: bool = False
    meta: dict = dataclasses.field(default_factory=dict)

    @property
    def stem(self) -> str:
        return Path(self.path).stem


def file_sha256(path: Path, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def image_size(path: Path) -> tuple[int, int]:
    """回傳 (width, height)，只讀檔頭（PIL lazy open）。"""
    from PIL import Image

    with Image.open(path) as im:
        return im.size
