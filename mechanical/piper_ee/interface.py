"""官方介面參考件（只放手冊標註或網格量得的特徵，不是完整的手臂模型）。

* J6 輸出端參考件（link6）：Ø38 圓盤 + 6×M3 底孔（PCD27）+ 3×Ø4 銷孔（PCD24.25）
* J6 殼體參考件（link5 端面環）：Ø57/Ø44 環 + 6×M3 底孔（PCD50）+ 2×Ø3 定位孔
* AgileX 官方法蘭：依手冊法蘭圖（MX56）建模；未標註的軸向/角度位置取自官方網格 flange.stl

參考件只在安裝面附近有意義（往手臂內延伸的厚度是示意），用於 SolidWorks 配合與干涉檢查。
法蘭孔徑與 D 面以「最小孔徑」（Ø40.02、18.01）建模，干涉檢查因此是最嚴苛情況。
"""

from __future__ import annotations

import cadquery as cq

from . import geom as g
from .params import get

REF_DEPTH = 8.0  # 參考件往手臂內示意的厚度


def j6_output_ref(ip: dict) -> cq.Solid:
    zf = get(ip, "j6_output.face_z")
    body = g.cyl(get(ip, "j6_output.outer_d"), zf - REF_DEPTH, zf)
    m3 = ip["j6_output"]["m3_taps"]
    pin = ip["j6_output"]["pin_holes"]
    tools = g.axial_holes(
        get(m3, "drill_d"), get(m3, "pcd"), g.pattern(get(m3, "phi0"), m3["step"], m3["count"]), zf - get(m3, "depth"), zf + 1
    )
    tools += g.axial_holes(
        get(pin, "d"), get(pin, "pcd"), g.pattern(get(pin, "phi0"), pin["step"], pin["count"]), zf - get(pin, "depth"), zf + 1
    )
    return g.cut_all(body, tools)


def j6_housing_ref(ip: dict) -> cq.Solid:
    h = ip["j6_housing"]
    zf = get(h, "face_z")
    body = g.cyl(get(h, "outer_d"), zf - REF_DEPTH, zf).cut(g.cyl(get(h, "bore_d"), zf - REF_DEPTH - 1, zf + 1))
    m3, dw = h["m3_taps"], h["dowel_holes"]
    tools = g.axial_holes(
        get(m3, "drill_d"), get(m3, "pcd"), g.pattern(get(m3, "phi0"), m3["step"], m3["count"]), zf - get(m3, "depth"), zf + 1
    )
    tools += g.axial_holes(
        get(dw, "d"), get(dw, "pcd"), g.pattern(get(dw, "phi0"), dw["step"], dw["count"]), zf - get(dw, "depth"), zf + 1
    )
    return g.cut_all(body, tools)


def flange_ref_local(ip: dict) -> cq.Solid:
    """官方法蘭（法蘭自身座標：底面中心為原點、D 面法向 180°）。"""
    f = ip["flange"]
    od, H = get(f, "outer_d"), get(f, "height")
    web = get(f, "web_thickness")
    bore_min = get(f, "bore_d") + f["bore_tol"][0]
    flat_min = get(f, "flat_dist") + f["flat_tol"][0]
    body = g.cyl(od, 0.0, H)
    tools: list[cq.Shape] = [
        g.d_profile_solid(bore_min, flat_min, get(f, "flat_phi"), get(f, "flat_corner_r"), web, H + 1.0),
    ]
    # 鎖 J6 的 6 個沉頭孔（由杯底沉入）
    c = f["csk_holes"]
    for p in g.pattern(get(c, "phi0"), c["step"], c["count"]):
        q = g.polar(get(c, "pcd") / 2.0, p)
        tools.append(g.cyl(get(c, "d"), -1.0, web + 1.0, q.x, q.y))
        tools.append(g.axial_csk(get(c, "d"), get(c, "csk_d"), q.x, q.y, web, downward=True))
    # 鎖工具的 4 個徑向沉頭孔
    r = f["radial_holes"]
    for p in g.pattern(get(r, "phi0"), r["step"], r["count"]):
        tools.append(g.radial_hole(get(r, "d"), p, get(r, "z"), od / 2.0 - get(r, "depth"), od / 2.0 + 1.0))
        tools.append(g.radial_csk(get(r, "d"), get(r, "csk_d"), p, get(r, "z"), od / 2.0))
    # 底面限位弧槽
    s = f["limit_slot"]
    tools.append(
        g.round_slot_arc(get(s, "r_in"), get(s, "r_out"), -1.0, get(s, "depth"), get(s, "phi_start"), get(s, "span"))
    )
    return g.cut_all(body, tools)


def flange_ref(ip: dict) -> cq.Solid:
    """官方法蘭放到 link6 座標（沉頭孔對準輸出端 M3）。"""
    return g.rotate_z(flange_ref_local(ip), get(ip, "flange.install_rotation"))
