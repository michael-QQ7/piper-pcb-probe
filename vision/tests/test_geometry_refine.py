"""精定位、介面規則、標定與修正、KiCad 解析、切片推理合併（不需要訓練好的模型）。"""

import math

import numpy as np
import pytest

from pcb_vision.calib import calibration_from_points, homography_from_points, img_to_pcb, pcb_to_img
from pcb_vision.correction import estimate_corrections, ransac_rigid2d
from pcb_vision.infer.sliced import Det, _touches_inner_border, nms
from pcb_vision.interface import (Calibration, ContactCandidate, VisionObservation, apply_contact_rules, json_schema)
from pcb_vision.refine.pads import refine_blob
from pcb_vision.refine.pins import refine_pins
from pcb_vision.synth.ic_pins import render
from pcb_vision.synth.kicad_render import load_board, parse_sexpr, ref_class, render_board


# ---------------------------------------------------------------- 引腳精定位（合成）
def _match_rate(res, meta):
    hits, errs = 0, []
    pitch_px = meta["pitch_mm"] * meta["px_per_mm"]
    for g in meta["leads"]:
        gc = np.array(g["contact"])
        ax = np.array(g["tip"]) - np.array(g["root"])
        ax /= np.linalg.norm(ax)
        best = None
        for l in res.leads:
            e = np.array(l.contact_xy) - gc
            lat = abs(e[0] * -ax[1] + e[1] * ax[0])
            if lat < 0.4 * pitch_px and abs(e @ ax) < 0.5 * meta["px_per_mm"]:
                best = lat if best is None else min(best, lat)
        if best is not None:
            hits += 1
            errs.append(best)
    return hits / len(meta["leads"]), errs


@pytest.mark.parametrize("pkg", ["soic", "qfp", "tssop"])
def test_refine_pins_synthetic(pkg):
    rng = np.random.default_rng(7)
    rates, errs, n_ok = [], [], 0
    for _ in range(8):
        img, meta = render(pkg, rng, 384, mask_color="green")
        r = refine_pins(img, meta["body_bbox"])
        rate, e = _match_rate(r, meta)
        rates.append(rate)
        errs += e
        n_ok += r.ok
    assert np.mean(rates) > 0.6, rates
    assert np.percentile(errs, 95) < 0.5            # px，合成資料
    assert n_ok >= 3


def test_marking_text_on_body_is_not_a_lead():
    """本體上的白色印字（亮、低飽和，像錫）不得被當成引腳（實拍影像曾出現的誤判）。"""
    import cv2

    rng = np.random.default_rng(11)
    for _ in range(6):
        img, meta = render("soic", rng, 384, mask_color="green")
        body = np.array(meta["body_poly"], np.float32)
        c = body.mean(0)
        inner = (c + 0.45 * (body - c)).astype(np.int32)       # 本體中央 45 % 區域畫「印字」
        cv2.fillPoly(img, [inner], (235, 235, 235))
        r = refine_pins(img, meta["body_bbox"])
        shrunk = (c + 0.85 * (body - c)).astype(np.float32)
        for l in r.leads:
            assert cv2.pointPolygonTest(shrunk, (float(l.contact_xy[0]), float(l.contact_xy[1])), False) < 0


def test_refine_pins_bga_never_ok():
    rng = np.random.default_rng(3)
    for _ in range(10):
        img, meta = render("bga", rng, 384)
        assert not refine_pins(img, meta["body_bbox"]).ok


def test_refine_blob_subpixel():
    import cv2

    img = np.full((80, 80, 3), (50, 110, 40), np.uint8)
    big = np.full((320, 320, 3), (50, 110, 40), np.uint8)
    cv2.circle(big, (int(4 * 37.3 + 1.5), int(4 * 41.6 + 1.5)), 4 * 5, (190, 190, 185), -1, cv2.LINE_AA)
    img = cv2.resize(big, (80, 80), interpolation=cv2.INTER_AREA)
    o = refine_blob(img, (30, 34, 45, 49), expect_round=True)
    assert o.ok
    assert math.hypot(o.circle_xy[0] - 37.3, o.circle_xy[1] - 41.6) < 0.2
    assert o.center_std_px < 0.3


# ---------------------------------------------------------------- 介面規則
def test_bbox_center_never_usable():
    cal = Calibration("calibrated", np.eye(3).tolist(), 0.1, 1e-5)
    c = ContactCandidate("x", None, "pad", [1, 2], 0.1, "bbox_center", True, "direct")
    assert not apply_contact_rules(c, cal).usable_for_probe
    assert "bbox_center_is_not_a_contact" in c.reasons


@pytest.mark.parametrize("acc,calib_ok,refine_ok,expect", [
    ("direct", True, True, True), ("partial", True, True, False), ("none", True, True, False),
    ("direct", False, True, False), ("direct", True, False, False)])
def test_contact_rules(acc, calib_ok, refine_ok, expect):
    cal = Calibration("calibrated" if calib_ok else "uncalibrated", np.eye(3).tolist() if calib_ok else None, 0.1, 1e-5)
    c = ContactCandidate("x", None, "lead", [1, 2], 0.2, "opencv_refine", refine_ok, acc)
    assert apply_contact_rules(c, cal).usable_for_probe is expect


def test_sigma_gate():
    cal = Calibration("calibrated", np.eye(3).tolist(), 0.1, 50e-6)      # 50 µm/px
    c = ContactCandidate("x", None, "lead", [1, 2], 2.0, "opencv_refine", True, "direct")  # 100 µm
    assert not apply_contact_rules(c, cal).usable_for_probe


def test_observation_json_roundtrip():
    obs = VisionObservation("img", [100, 80], Calibration())
    obs.contacts.append(ContactCandidate("c0", None, "pad", [1.0, 2.0], 0.1, "opencv_refine", True, "direct"))
    back = VisionObservation.from_json(obs.to_json())
    assert back.contacts[0].image_xy == [1.0, 2.0]
    sch = json_schema()
    assert set(sch["required"]) <= set(obs.__dataclass_fields__)


# ---------------------------------------------------------------- 標定與修正
def test_homography_calibration():
    H = np.array([[15000.0, 30.0, 40.0], [-20.0, -15000.0, 1300.0], [1e-3, 2e-3, 1.0]])
    P = np.array([[0.0, 0.0], [0.1, 0.0], [0.1, 0.08], [0.0, 0.08], [0.05, 0.04], [0.02, 0.07]])
    I = pcb_to_img(H, P)
    He, st = homography_from_points(P, I)
    assert st["rmse_px"] < 1e-3
    np.testing.assert_allclose(img_to_pcb(He, I), P, atol=1e-7)   # 0.1 µm
    cal = calibration_from_points(P, I)
    assert cal.status == "calibrated" and 5e-5 < cal.m_per_px < 8e-5


def test_ransac_rigid_with_outliers():
    rng = np.random.default_rng(0)
    src = rng.uniform(0, 0.1, (30, 2))
    th, t = math.radians(0.7), np.array([3e-4, -2e-4])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    dst = src @ R.T + t + rng.normal(0, 5e-6, src.shape)
    dst[:5] += 1e-3                                    # 5 個錯配
    r = ransac_rigid2d(src, dst, tol=3e-5)
    assert r["inliers"].sum() == 25
    assert abs(r["theta_rad"] - th) < 1e-3
    np.testing.assert_allclose(r["t"], t, atol=2e-5)


def test_estimate_corrections_end_to_end():
    s = 15000.0
    H = np.array([[s, 0, 20.0], [0, -s, 1500.0], [0, 0, 1]])
    cal = Calibration("calibrated", H.tolist(), 0.0, 1 / s)
    nominal = {f"P{i}": (0.01 * (i % 5) + 0.005, 0.01 * (i // 5) + 0.005) for i in range(15)}
    shift = np.array([2e-4, -1e-4])
    cands = []
    for i, (k, v) in enumerate(nominal.items()):
        o = np.array(v) + shift
        if k == "P3":
            o = o + 3e-4                                # 局部偏差 → 應被拒絕
        u = pcb_to_img(H, [o])[0]
        cands.append(apply_contact_rules(ContactCandidate(f"c{i}", None, "pad", list(u), 0.1, "opencv_refine", True, "direct"), cal))
    corr, glob = estimate_corrections(nominal, cands, cal, gate_m=0.8e-3, tol_m=0.05e-3)
    st = {c.target_id: c.status for c in corr}
    assert st["P3"] == "rejected" and sum(v == "accepted" for v in st.values()) == 14
    assert abs(glob["tx_m"] - shift[0]) < 1e-6 and abs(glob["ty_m"] - shift[1]) < 1e-6


def test_uncalibrated_gives_no_corrections():
    corr, glob = estimate_corrections({"TP1": (0.05, 0.04)}, [], Calibration())
    assert glob is None and corr[0].status == "no_observation"


# ---------------------------------------------------------------- KiCad
MINI_PCB = """(kicad_pcb (version 20240108)
  (gr_rect (start 100 100) (end 130 120) (layer "Edge.Cuts"))
  (footprint "R_0603" (layer "F.Cu") (at 110 110 90)
    (property "Reference" "R1")
    (pad "1" smd roundrect (at -0.8 0 90) (size 0.8 0.9) (layers "F.Cu" "F.Paste" "F.Mask"))
    (pad "2" smd roundrect (at 0.8 0 90) (size 0.8 0.9) (layers "F.Cu" "F.Paste" "F.Mask"))
    (fp_line (start -0.8 -0.4) (end 0.8 -0.4) (layer "F.Fab")))
  (footprint "TestPoint" (layer "F.Cu") (at 120 105)
    (property "Reference" "TP1")
    (pad "1" smd circle (at 0 0) (size 1.0 1.0) (layers "F.Cu" "F.Mask")))
  (segment (start 110 109.2) (end 120 105) (width 0.25) (layer "F.Cu")))
"""


def test_kicad_parse_and_render(tmp_path):
    p = tmp_path / "mini.kicad_pcb"
    p.write_text(MINI_PCB)
    assert parse_sexpr("(a (b 1) \"x y\")") == ["a", ["b", "1"], "x y"]
    b = load_board(p, 1)
    r1 = next(f for f in b["footprints"] if f.ref == "R1")
    xs = sorted(round(pd.xy[1], 3) for pd in r1.pads)
    assert xs == [109.2, 110.8] and all(abs(pd.xy[0] - 110) < 1e-9 for pd in r1.pads)   # 旋轉 90°：沿 y 排列
    img, meta = render_board(b, 20.0)
    tp = next(q for q in meta["pads"] if q["ref"] == "TP1")
    np.testing.assert_allclose(tp["pcb_xy_m"], [0.020, 0.015], atol=1e-9)              # 左下原點、y 向上
    np.testing.assert_allclose(pcb_to_img(np.array(meta["H_img_from_pcb"]), [tp["pcb_xy_m"]])[0], tp["image_xy"], atol=1e-6)
    o = refine_blob(img, (tp["image_xy"][0] - 15, tp["image_xy"][1] - 15, tp["image_xy"][0] + 15, tp["image_xy"][1] + 15),
                    expect_round=True)
    assert math.hypot(o.circle_xy[0] - tp["image_xy"][0], o.circle_xy[1] - tp["image_xy"][1]) < 0.5
    assert ref_class("TP3") == "test_point" and ref_class("U12") == "ic" and ref_class("FID1") == "fiducial"


# ---------------------------------------------------------------- 切片合併
def test_nms_and_border_filter():
    d = [Det("ic", 0.9, (10, 10, 50, 50)), Det("ic", 0.8, (11, 11, 51, 51)), Det("pad", 0.7, (11, 11, 51, 51))]
    k = nms(d, 0.5)
    assert len(k) == 2 and {x.cls for x in k} == {"ic", "pad"}
    assert _touches_inner_border((600, 10, 639.5, 40), (0, 0, 640, 640), (1000, 1000))
    assert not _touches_inner_border((600, 10, 639.5, 40), (0, 0, 640, 640), (640, 1000))
