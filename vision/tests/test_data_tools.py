"""資料集工具：格式互轉、類別映射、QA、去重、分組切分、統計、切片、增強。"""

import numpy as np
import pytest

from pcb_vision.data import clean, dedup, split, stats
from pcb_vision.data.augment import PERTURBATIONS, rotate
from pcb_vision.data.formats import (read_coco, read_voc, read_yolo_label, write_coco, write_voc, write_yolo_label)
from pcb_vision.data.records import Ann, Sample
from pcb_vision.data.tiling import clip_ann, tile_grid


def _sample(path, group="g", anns=None, w=80, h=64):
    return Sample(path, w, h, anns if anns is not None else [Ann("ic", (10.0, 12.0, 30.5, 40.0)),
                                                           Ann("pad", (50.0, 5.0, 55.0, 9.0), [(52.5, 7.0, 2)])],
                  group=group)


def test_yolo_coco_voc_roundtrip(img_dir, tmp_path):
    s = _sample(img_dir / "a.png")
    names = ["ic", "pad"]
    write_yolo_label(s, tmp_path / "a.txt", names, kpt_count=1)
    back = read_yolo_label(tmp_path / "a.txt", names, s.width, s.height, kpt_count=1)
    assert [a.cls for a in back] == ["ic", "pad"]
    np.testing.assert_allclose(back[0].bbox, s.anns[0].bbox, atol=1e-3)
    np.testing.assert_allclose(back[1].keypoints[0][:2], (52.5, 7.0), atol=1e-3)
    write_coco([s], tmp_path / "c.json", names, keypoint_names=["c"])
    c = read_coco(tmp_path / "c.json", img_dir)
    np.testing.assert_allclose(c[0].anns[0].bbox, s.anns[0].bbox)
    assert c[0].anns[1].keypoints[0][2] == 2
    write_voc(s, tmp_path / "a.xml")
    v = read_voc(tmp_path / "a.xml", img_dir)
    np.testing.assert_allclose(v.anns[0].bbox, s.anns[0].bbox, atol=0.01)


def test_remap_and_qa():
    s = Sample("x.png", 100, 100, [Ann("Resistor Jumper", (-5, 10, 20, 30)), Ann("Unknown Unlabeled", (0, 0, 5, 5)),
                                   Ann("NewClass", (0, 0, 5, 5)), Ann("IC", (10, 10, 10.2, 40)),
                                   Ann("IC", (50, 50, 70, 70)), Ann("IC", (50, 50, 70, 70.1))])
    rep = clean.remap([s], {"Resistor Jumper": "resistor", "IC": "ic", "Unknown Unlabeled": None})
    assert rep["dropped"] == {"Unknown Unlabeled": 1} and rep["unmapped"] == {"NewClass": 1}
    qa = clean.qa_fix([s])
    assert qa.issues["clipped_out_of_bounds"] == 1
    assert qa.issues["removed_degenerate"] == 1
    assert qa.issues["removed_duplicate"] == 1
    assert [a.cls for a in s.anns] == ["resistor", "ic"]
    assert s.anns[0].bbox[0] == 0.0


def test_dedup_exact_and_near(img_dir):
    ss = [_sample(img_dir / n, group=n) for n in ("a.png", "a_near.png", "b.png", "a_copy.png")]
    r = dedup.find_duplicates(ss, hamming=6)
    assert len(r["exact"]) == 1                       # a.png 與 a_copy.png 位元組相同
    cl = r["cluster_of"]
    assert cl[0] == cl[1] == cl[3] and cl[2] != cl[0]  # 近似重複併成同一群
    kept = dedup.drop_exact_duplicates(ss, r["exact"])
    assert len(kept) == 3


def test_grouped_split_no_leak_and_ratio():
    ss = []
    rng = np.random.default_rng(1)
    for g in range(60):
        for k in range(int(rng.integers(1, 5))):
            cls = "test_point" if g % 17 == 0 else "ic"
            ss.append(Sample(f"{g}_{k}.png", 10, 10, [Ann(cls, (0, 0, 5, 5))], group=f"board{g}"))
    parts = split.grouped_split(ss, (0.7, 0.15, 0.15), seed=3)
    assert split.check_no_leak(parts) == []
    n = len(ss)
    assert abs(len(parts["train"]) / n - 0.7) < 0.08
    # 稀有類別（test_point，4 個群組）在每個切分都至少出現一次
    for k in ("train", "val", "test"):
        assert any(a.cls == "test_point" for s in parts[k] for a in s.anns)
    again = split.grouped_split([Sample(s.path, 10, 10, s.anns, group=s.group) for s in ss], (0.7, 0.15, 0.15), seed=3)
    assert sorted(s.path for s in again["test"]) == sorted(s.path for s in parts["test"])


def test_stats_bins():
    ss = [Sample("a.png", 640, 640, [Ann("resistor", (0, 0, 4, 4)), Ann("ic", (0, 0, 40, 40))])]
    st = stats.dataset_stats(ss)
    assert st["size_px"]["resistor"]["bins"] == {"tiny<8": 1}
    assert st["size_px"]["ic"]["bins"] == {"normal32-96": 1}
    st2 = stats.dataset_stats(ss, train_imgsz=320)       # 縮半 → ic 20 px
    assert st2["size_px"]["ic"]["bins"] == {"medium16-32": 1}


def test_tiling_cover_and_clip():
    boxes = tile_grid(1000, 700, 640, 0.25)
    cov = np.zeros((700, 1000), bool)
    for x0, y0, x1, y1 in boxes:
        cov[y0:y1, x0:x1] = True
        assert x1 - x0 <= 640 and y1 - y0 <= 640
    assert cov.all()
    a = Ann("ic", (600.0, 10.0, 700.0, 50.0))
    c = clip_ann(a, (0, 0, 640, 640), min_visible=0.3)
    assert c is not None and c.bbox[2] == 640 and c.attrs["truncated"] == 1
    assert clip_ann(a, (0, 0, 640, 640), min_visible=0.5) is None


def test_rotate_labels_follow_image():
    img = np.zeros((100, 100, 3), np.uint8)
    img[10:20, 60:90] = 255
    a = Ann("pad", (60.0, 10.0, 90.0, 20.0))
    out, anns = rotate(img, [a], 90.0)                 # 逆時針 90°
    ys, xs = np.nonzero(out[..., 0] > 128)
    x0, y0, x1, y1 = anns[0].bbox
    assert abs(xs.min() - x0) <= 1.5 and abs(xs.max() + 1 - x1) <= 1.5
    assert abs(ys.min() - y0) <= 1.5 and abs(ys.max() + 1 - y1) <= 1.5


@pytest.mark.parametrize("op", sorted(PERTURBATIONS))
def test_perturbations_run(op):
    rng = np.random.default_rng(0)
    img = np.full((64, 64, 3), (40, 120, 50), np.uint8)
    img[20:30, 20:40] = 200
    out, anns = PERTURBATIONS[op](img, [Ann("pad", (20.0, 20.0, 40.0, 30.0))], rng)
    assert out.shape == img.shape and out.dtype == np.uint8
