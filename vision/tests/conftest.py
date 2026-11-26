import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


@pytest.fixture
def img_dir(tmp_path):
    """三張小影像（兩張屬同一 group 的近似重複、一張不同）。"""
    import cv2

    rng = np.random.default_rng(0)
    base = (rng.random((64, 80, 3)) * 255).astype(np.uint8)
    other = (rng.random((64, 80, 3)) * 255).astype(np.uint8)
    p = tmp_path / "imgs"
    p.mkdir()
    cv2.imwrite(str(p / "a.png"), base)
    near = np.clip(base.astype(int) + rng.integers(-2, 3, base.shape), 0, 255).astype(np.uint8)
    cv2.imwrite(str(p / "a_near.png"), near)
    cv2.imwrite(str(p / "b.png"), other)
    cv2.imwrite(str(p / "a_copy.png"), base)
    return p
