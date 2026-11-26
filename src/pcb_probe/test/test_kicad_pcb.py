"""KiCad 解析器單元測試（不需要 KiCad、ROS）。

參考值 test/data/*_pcbnew_pads.json 由 tools/kicad/make_demo_board.py 以 **KiCad 7.0.11 pcbnew API** 讀出
（PAD::GetPosition / GetOrientationDegrees / GetNetname），是獨立於本解析器的參考。
"""

import json
import math
import os

import pytest

from pcb_probe.kicad_pcb import (KicadParseError, PadFilter, load_board, pad_probe_point, parse_board,
                                 parse_sexpr, rot_k, select_pads, to_json_dict, write_csv)
from pcb_probe.kicad_viz import board_svg

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(os.path.dirname(HERE), "config")
DEMO = os.path.join(CFG, "boards", "pcb_demo.kicad_pcb")
LEGACY = os.path.join(HERE, "data", "legacy_v5.kicad_pcb")


def _ref(name):
    with open(os.path.join(HERE, "data", f"{name}_pcbnew_pads.json"), encoding="utf-8") as f:
        return json.load(f)


def _angle_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


@pytest.mark.parametrize("path,refname", [(DEMO, "pcb_demo"), (LEGACY, "legacy_v5")])
def test_pads_match_kicad_pcbnew(path, refname):
    """每個焊盤的全域座標、絕對角、網路、銅層與 KiCad pcbnew 一致（含旋轉 45°/90°/270°、反面翻面）。"""
    board = load_board(path)
    ref = _ref(refname)
    n = 0
    for rf in ref["footprints"]:
        fp = board.footprint(rf["ref"])
        assert fp.layer == rf["layer"]
        assert math.hypot(fp.kicad_xy[0] - rf["x"], fp.kicad_xy[1] - rf["y"]) < 1e-6
        assert _angle_diff(fp.angle, rf["angle_deg"]) < 1e-9
        assert [p.number for p in fp.pads] == [p["number"] for p in rf["pads"]]
        for rp, p in zip(rf["pads"], fp.pads):
            assert math.hypot(p.kicad_xy[0] - rp["x"], p.kicad_xy[1] - rp["y"]) < 1e-5, p.name   # KiCad 內部 1 nm 整數
            assert _angle_diff(p.angle, rp["angle_deg"]) < 1e-9, p.name
            assert p.net == rp["net"], p.name
            assert tuple(p.size) == pytest.approx(tuple(rp["size"]), abs=1e-6)
            if p.pad_type != "np_thru_hole":   # KiCad 把 NPTH 也算在銅層上（間距用），本解析器視為無銅
                cu = {"F.Cu": "top", "B.Cu": "bottom"}
                assert p.copper == tuple(cu[c] for c in rp["copper"]), p.name
            n += 1
    assert n == len(board.pads())
    # 板框：KiCad 的外接矩形含線寬一半
    bb = board.outline_bbox_kicad()
    rb = ref["edge_bbox_mm"]
    assert all(abs(a - b) <= 0.051 for a, b in zip(bb, rb))
    assert board.thickness_mm == pytest.approx(ref["board_thickness_mm"])


def test_demo_board_matches_phase2_scene():
    """KiCad 演示板的 TP1–TP4 = 第二階段場景 pcb_demo.yaml 的測點（pcb 座標，m）。"""
    import yaml
    with open(os.path.join(CFG, "scenes", "pcb_demo.yaml"), encoding="utf-8") as f:
        scene = yaml.safe_load(f)
    board = load_board(DEMO)
    assert board.board_size_mm() == pytest.approx((100.0, 80.0))
    for name, tp in scene["pcb"]["test_points"].items():
        xyz, n = pad_probe_point(board, board.pad(f"{name}.1"))
        assert xyz == pytest.approx(tp["xyz"], abs=1e-9)
        assert n == [0.0, 0.0, 1.0]
    # 高元件位置與場景碰撞模型一致
    c1 = board.footprint("C1")
    assert (c1.pads[0].pcb_xy[0] + c1.pads[1].pcb_xy[0]) / 2 == pytest.approx(35.0)
    assert c1.pcb_xy[1] == pytest.approx(60.0)


def test_local_to_global_formula_and_rotation_sense():
    """手算：封裝 (155, 68) 旋轉 45°，局部 (−2.475, −1.905)：
    x' = x cos + y sin = −4.38 / √2 = −3.0971277，y' = −x sin + y cos = 0.57 / √2 = 0.4030509（KiCad y 向下）。"""
    x, y = rot_k(-2.475, -1.905, 45.0)
    assert (155 + x, 68 + y) == pytest.approx((155 - 4.38 / math.sqrt(2), 68 + 0.57 / math.sqrt(2)), abs=1e-12)
    # 螢幕逆時針 90°：右 → 上（y 向下座標中 y 變小）
    assert rot_k(1.0, 0.0, 90.0) == pytest.approx((0.0, -1.0))
    board = load_board(DEMO)
    u1 = board.pad("U1.1")
    assert u1.pcb_xy == pytest.approx((55 - 4.38 / math.sqrt(2), 62 - 0.57 / math.sqrt(2)), abs=1e-9)   # pcb：y 向上
    assert u1.angle == pytest.approx(45.0) and u1.angle_rel == pytest.approx(0.0)
    r2 = board.pad("R2.1")
    assert r2.pcb_xy == pytest.approx((62.0, 19.175), abs=1e-9)
    assert r2.angle == pytest.approx(90.0)


def test_bottom_side_flip_and_probe_point():
    board = load_board(DEMO)
    q1 = board.footprint("Q1")
    assert q1.side == "bottom" and q1.angle == pytest.approx(-30.0)
    # KiCad 翻面（上下鏡射）後，1 腳局部 y 由 +0.95 變 −0.95
    assert q1.pads[0].local_xy == pytest.approx((-1.1375, -0.95))
    assert all(p.copper == ("bottom",) and p.exposed == ("bottom",) for p in q1.pads)
    tp5 = board.pad("TP5.1")
    xyz, n = pad_probe_point(board, tp5, side="bottom")
    assert xyz == pytest.approx([0.030, 0.050, -0.0016])
    assert n == [0.0, 0.0, -1.0]
    c1 = board.pad("C1.1")
    assert c1.side == "both" and c1.exposed == ("top", "bottom")
    h1 = board.pad("H1")
    assert h1.pad_type == "np_thru_hole" and not h1.probeable


def test_origin_modes():
    board = load_board(DEMO)
    a = board.pad("TP1.1").pcb_xy
    board.set_origin("aux_axis")           # 演示板 aux origin = 板左下角
    assert board.pad("TP1.1").pcb_xy == pytest.approx(a)
    board.set_origin("page")
    assert board.pad("TP1.1").pcb_xy == pytest.approx((150.0, -90.0))
    board.set_origin([150.0, 90.0])
    assert board.pad("TP1.1").pcb_xy == pytest.approx((0.0, 0.0))
    leg = load_board(LEGACY)
    assert leg.outline_bbox_kicad() == pytest.approx((35.0, 50.0, 100.0, 80.0), abs=1e-9)   # KiCad 5 圓弧
    leg.set_origin("aux_axis")             # (50, 80)
    assert leg.pad("TP9.1").pcb_xy == pytest.approx((20.0, 5.0))
    with pytest.raises(KicadParseError):
        load_board(DEMO).set_origin("grid")   # 演示板沒有 grid_origin


def test_selection_filters():
    board = load_board(DEMO)
    sel, exc = select_pads(board, {"refs": ["TP*"], "side": "top"})
    assert [p.name for p in sel] == ["TP1.1", "TP2.1", "TP3.1", "TP4.1"]
    reasons = dict(exc)
    assert "bottom 面" not in reasons["TP5.1"] and "top 面沒有裸露銅" in reasons["TP5.1"]
    sel, exc = select_pads(board, {"refs": ["U1"]})
    assert "U1.5" not in [p.name for p in sel] and "無網路" in dict(exc)["U1.5"]
    sel, _ = select_pads(board, {"nets": ["GND"], "side": "top"})
    assert {p.name for p in sel} == {"TP2.1", "R2.2", "U1.4", "C1.2", "J1.2"}
    sel, _ = select_pads(board, {"refs": ["*"], "side": "bottom"})
    assert {"TP5.1", "Q1.1", "R3.2", "C1.1", "J1.1"} <= {p.name for p in sel}
    assert not ({"TP1.1", "R1.1", "H1", "FID1"} & {p.name for p in sel})
    sel, _ = select_pads(board, {"pad_types": ["smd"], "exclude_nets": ["+3V3"], "refs": ["TP*", "R1"]})
    assert [p.name for p in sel] == ["R1.2", "TP2.1", "TP3.1", "TP4.1"]
    with pytest.raises(KicadParseError):
        PadFilter.from_dict({"sides": "top"})
    with pytest.raises(KicadParseError):
        PadFilter.from_dict({"side": "left"})


def test_kicad8_and_name_only_nets():
    """KiCad 8+（property "Reference"）與只有網路名稱的寫法（較新版本）。"""
    text = """(kicad_pcb (version 20240108) (generator "pcbnew") (generator_version "8.0")
      (general (thickness 1.0))
      (net 0 "") (net 1 "GND")
      (footprint "TestPoint:TP" (layer "F.Cu") (uuid "a") (at 10 20 180)
        (property "Reference" "TP7" (at 0 0 0) (layer "F.SilkS"))
        (property "Value" "TP" (at 0 0 0) (layer "F.Fab"))
        (attr smd dnp)
        (pad "1" smd circle (at 1 0 180) (size 1 1) (layers "F.Cu" "F.Mask") (net 1 "GND"))
        (pad "2" smd circle (at 2 0 180) (size 1 1) (layers "F.Cu" "F.Mask") (net "SIG"))
        (pad "3" smd circle (at 3 0 180) (size 1 1) (layers "F.Cu") (net 1)))
      (gr_rect (start 0 0) (end 30 25) (layer "Edge.Cuts"))
      (gr_arc (start 30 0) (mid 37.0711 12.5) (end 30 25) (layer "Edge.Cuts")))"""
    b = parse_board(text)
    fp = b.footprint("TP7")
    assert fp.value == "TP" and fp.dnp and b.thickness_mm == 1.0
    assert b.pad("TP7.1").kicad_xy == pytest.approx((9.0, 20.0))
    assert b.pad("TP7.1").net == "GND" and b.pad("TP7.2").net == "SIG" and b.pad("TP7.3").net == "GND"
    assert b.pad("TP7.3").exposed == ()          # 沒有阻焊開窗 → 不可探測
    assert b.outline_bbox_kicad()[2] == pytest.approx(37.0711, abs=0.01)   # 三點圓弧的最右點 = mid
    sel, exc = select_pads(b, {})
    assert sel == [] and "DNP" in dict(exc)["TP7.1"]
    sel, _ = select_pads(b, {"include_dnp": True})
    assert [p.name for p in sel] == ["TP7.1", "TP7.2"]


def test_sexpr_errors_and_escapes():
    assert parse_sexpr('(a "b \\"c\\"" (d 1))') == [["a", 'b "c"', ["d", "1"]]]
    with pytest.raises(KicadParseError):
        parse_sexpr("(a (b)")
    with pytest.raises(KicadParseError):
        parse_sexpr("(a))")
    with pytest.raises(KicadParseError):
        parse_board("(kicad_sch (version 1))")


def test_exports(tmp_path):
    board = load_board(DEMO)
    sel, _ = select_pads(board, {"refs": ["TP*"]})
    d = to_json_dict(board, sel)
    assert d["board"]["board_size_mm"] == [100.0, 80.0]
    assert sum(len(f["pads"]) for f in d["footprints"]) == 4
    json.dumps(d, ensure_ascii=False)
    n = write_csv(board, tmp_path / "pads.csv")
    assert n == len(board.pads())
    import csv
    with open(tmp_path / "pads.csv", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    tp1 = next(r for r in rows if r["name"] == "TP1.1")
    assert float(tp1["x_mm"]) == 50.0 and float(tp1["y_mm"]) == 40.0 and tp1["net"] == "+3V3"
    svg = board_svg(board, selected=sel, order=[p.name for p in sel], states={"TP1.1": "pass"})
    assert svg.startswith("<svg") and svg.count("<circle") > 10 and "pcb origin" in svg
