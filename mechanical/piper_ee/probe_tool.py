"""自行設計零件（探針末端執行器 v0.1）。

全部零件建在 link6 座標（原點 = J6 輸出端安裝面中心，z 朝外 = 探針方向）。
flange 版的底座先在「法蘭座標」建模（與官方法蘭同一角度參考，D 面法向 180°），再與法蘭一起轉 install_rotation。

回傳 ToolBuild：parts（名稱 → Part）與 layout（各關鍵高度，供驗證與文件使用）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cadquery as cq

from . import geom as g
from .params import get

VARIANTS = ("flange", "direct")


@dataclass
class Part:
    name: str
    shape: cq.Shape
    material: str
    density: float  # g/cm^3
    color: tuple[float, float, float, float]
    kind: str  # custom / purchased / placeholder / reference
    note: str = ""

    @property
    def volume_mm3(self) -> float:
        return g.volume(self.shape)

    @property
    def mass_g(self) -> float:
        return self.volume_mm3 * 1e-3 * self.density


@dataclass
class ToolBuild:
    variant: str
    parts: dict[str, Part] = field(default_factory=dict)
    layout: dict[str, float] = field(default_factory=dict)


def _mat(tp: dict, key: str) -> tuple[str, float]:
    m = tp["materials"][key]
    return m["name"], float(m["density"])


# ---------------------------------------------------------------- 底座


def _boss_features(tp: dict, base_z: float) -> tuple[cq.Shape, list[cq.Shape], dict[str, float]]:
    """軸套本體與要切除的特徵（探針桿座孔、電纜袋、電纜槽、止付螺絲孔）。"""
    b, t = tp["boss"], tp["tube"]
    d, h = get(b, "d"), get(b, "h")
    top = base_z + h
    seat_z = top - get(b, "tube_seat_depth")
    pocket_z0 = seat_z - get(b, "cable_pocket_h")
    body = g.cyl(d, base_z, top)
    tools: list[cq.Shape] = [
        g.cyl(get(t, "od"), seat_z, top + 1.0),
        g.cyl(get(b, "cable_pocket_d"), pocket_z0, seat_z + 0.01),
    ]
    # 電纜槽：從電纜袋徑向通到軸套外側
    w = get(b, "cable_slot_w")
    slot_h = seat_z - (pocket_z0 + 0.5)
    slot = cq.Solid.makeBox(d, w, slot_h, cq.Vector(0, -w / 2.0, pocket_z0 + 0.5))
    tools.append(g.rotate_z(slot, get(b, "cable_slot_phi")))
    # 止付螺絲（M3）孔：位於座孔深度中點
    zs = seat_z + get(b, "tube_seat_depth") / 2.0
    for p in get(b, "set_screw_phi"):
        tools.append(g.radial_hole(get(b, "set_screw_d"), p, zs, get(t, "od") / 2.0 - 0.5, d / 2.0 + 1.0))
    lay = {"boss_base_z": base_z, "boss_top_z": top, "tube_seat_z": seat_z, "cable_pocket_z0": pocket_z0, "set_screw_z": zs}
    return body, tools, lay


def adapter_flange(ip: dict, tp: dict) -> tuple[cq.Shape, dict[str, float]]:
    a = tp["adapter_flange"]
    f = ip["flange"]
    H = get(f, "height")
    z0 = get(a, "spigot_bottom_z")
    spigot = g.d_profile_solid(
        get(a, "spigot_d"), get(a, "flat_dist"), get(f, "flat_phi"), get(a, "flat_corner_r"), z0, H
    )
    shoulder_top = H + get(a, "shoulder_h")
    shoulder = g.cyl(get(a, "shoulder_d"), H, shoulder_top)
    boss, boss_tools, lay = _boss_features(tp, shoulder_top)
    body = spigot.fuse(shoulder).fuse(boss).clean()
    tools = list(boss_tools)
    # 4 個徑向 M3 攻牙底孔，與法蘭徑向孔同軸
    r = f["radial_holes"]
    rs = get(a, "spigot_d") / 2.0
    for p in g.pattern(get(r, "phi0"), r["step"], r["count"]):
        tools.append(g.radial_hole(get(a, "radial_tap_drill_d"), p, get(r, "z"), rs - get(a, "radial_tap_depth"), rs + 1.0))
    part = g.cut_all(body, tools)
    part = g.rotate_z(part, get(f, "install_rotation"))
    lay.update({"spigot_bottom_z": z0, "shoulder_bottom_z": H, "shoulder_top_z": shoulder_top})
    return part, lay


def adapter_direct(ip: dict, tp: dict) -> tuple[cq.Shape, dict[str, float]]:
    a = tp["adapter_direct"]
    out = ip["j6_output"]
    zf = get(out, "face_z")
    ph = get(a, "plate_h")
    plate = g.cyl(get(a, "plate_d"), zf, zf + ph)
    boss, boss_tools, lay = _boss_features(tp, zf + ph)
    body = plate.fuse(boss).clean()
    tools = list(boss_tools)
    m3 = out["m3_taps"]
    web = get(a, "screw_web")
    for p in g.pattern(get(m3, "phi0"), m3["step"], m3["count"]):
        q = g.polar(get(m3, "pcd") / 2.0, p)
        tools.append(g.cyl(get(a, "screw_clear_d"), zf - 1.0, zf + ph + 1.0, q.x, q.y))
        tools.append(g.cyl(get(a, "cbore_d"), zf + web, zf + ph + 1.0, q.x, q.y))
    # 2 支定位銷壓入孔（用 J6 的 3 個 Ø4 銷孔中的前兩個）
    pin = out["pin_holes"]
    pin_in = get(a, "pin_len") - get(a, "pin_protrude")
    for p in g.pattern(get(pin, "phi0"), pin["step"], 2):
        q = g.polar(get(pin, "pcd") / 2.0, p)
        tools.append(g.cyl(get(a, "pin_d"), zf - 1.0, zf + pin_in + 0.5, q.x, q.y))
    part = g.cut_all(body, tools)
    lay.update({"plate_bottom_z": zf, "plate_top_z": zf + ph})
    return part, lay


def dowel_pins(ip: dict, tp: dict) -> dict[str, cq.Shape]:
    """direct 版定位銷：1 支圓銷 + 1 支菱形銷（伸出段沿兩銷連線方向削邊，避免過定位）。"""
    a = tp["adapter_direct"]
    pin = ip["j6_output"]["pin_holes"]
    zf = get(ip, "j6_output.face_z")
    d = get(a, "pin_d")
    z0 = zf - get(a, "pin_protrude")
    z1 = z0 + get(a, "pin_len")
    phis = g.pattern(get(pin, "phi0"), pin["step"], 2)
    q1, q2 = (g.polar(get(pin, "pcd") / 2.0, p) for p in phis)
    pins = {"dowel_pin_round": g.cyl(d, z0, z1, q1.x, q1.y)}
    # 菱形銷：伸出段（z0→zf）沿連線方向只留 across_flats 寬
    across = d / 2.0
    line_phi = math.degrees(math.atan2(q2.y - q1.y, q2.x - q1.x))
    shank = g.cyl(d, zf, z1, q2.x, q2.y)
    tip = g.cyl(d, z0, zf, q2.x, q2.y)
    keep = cq.Solid.makeBox(across, 2 * d, zf - z0, cq.Vector(-across / 2.0, -d, z0))
    keep = keep.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), line_phi).translate(cq.Vector(q2.x, q2.y, 0))
    pins["dowel_pin_diamond"] = shank.fuse(tip.intersect(keep)).clean()
    return pins


# ---------------------------------------------------------------- 探針桿、針座、探針


def probe_stack(tp: dict, seat_z: float) -> tuple[dict[str, cq.Shape], dict[str, float]]:
    t, s, pp = tp["tube"], tp["tip_insert"], tp["probe_placeholder"]
    tcp = get(tp, "tcp_target_z")
    protr = get(pp, "protrusion")
    nose_len = get(s, "nose_len")
    tube_len = tcp - protr - nose_len - seat_z
    if tube_len <= get(s, "shank_len") + 5.0:
        raise ValueError(f"探針桿長度 {tube_len:.2f} mm 太短，請調整 tcp_target_z 或軸套高度")
    front = seat_z + tube_len
    tube = g.cyl(get(t, "od"), seat_z, front).cut(g.cyl(get(t, "id"), seat_z - 1.0, front + 1.0))
    tube = tube.cut(
        g.radial_hole(get(t, "retain_hole_d"), 0.0, front - get(t, "retain_hole_from_end"), get(t, "id") / 2.0 - 0.5, get(t, "od") / 2.0 + 1.0)
    ).clean()
    nose_end = front + nose_len
    shank = g.cyl(get(s, "shank_d"), front - get(s, "shank_len"), front)
    nose = g.cone(get(s, "nose_d0"), get(s, "nose_d1"), front, nose_end)
    insert = shank.fuse(nose).cut(g.cyl(get(s, "probe_bore_d"), front - get(s, "shank_len") - 1.0, nose_end + 1.0)).clean()
    tip_z = nose_end + protr
    cone_len = get(pp, "tip_cone_len")
    probe = (
        g.cyl(get(pp, "receptacle_d"), nose_end - get(pp, "receptacle_len"), nose_end)
        .fuse(g.cyl(get(pp, "body_d"), nose_end, tip_z - cone_len))
        .fuse(g.cone(get(pp, "body_d"), 0.0, tip_z - cone_len, tip_z))
        .clean()
    )
    lay = {
        "tube_rear_z": seat_z,
        "tube_front_z": front,
        "tube_len": tube_len,
        "insert_rear_z": front - get(s, "shank_len"),
        "nose_end_z": nose_end,
        "receptacle_rear_z": nose_end - get(pp, "receptacle_len"),
        "tip_z": tip_z,
    }
    return {"tube": tube, "tip_insert": insert, "probe": probe}, lay


# ---------------------------------------------------------------- 組合


COLORS = {
    "reference": (0.62, 0.64, 0.68, 0.35),
    "flange": (0.55, 0.57, 0.60, 1.0),
    "adapter": (0.20, 0.45, 0.80, 1.0),
    "tube": (0.80, 0.80, 0.82, 1.0),
    "tip_insert": (0.85, 0.65, 0.13, 1.0),
    "probe": (0.80, 0.15, 0.15, 1.0),
    "pin": (0.30, 0.30, 0.30, 1.0),
}


def build(ip: dict, tp: dict, variant: str, with_refs: bool = True) -> ToolBuild:
    from . import interface  # 避免循環匯入

    if variant not in VARIANTS:
        raise ValueError(f"variant 必須是 {VARIANTS}")
    tb = ToolBuild(variant=variant)
    if with_refs:
        tb.parts["J6_output_ref"] = Part("J6_output_ref", interface.j6_output_ref(ip), "參考件", 0.0, COLORS["reference"], "reference", "link6 輸出端（示意厚度）")
        tb.parts["J6_housing_ref"] = Part("J6_housing_ref", interface.j6_housing_ref(ip), "參考件", 0.0, COLORS["reference"], "reference", "link5 殼體端面（示意厚度，不隨 J6 轉）")
    if variant == "flange":
        name, rho = _mat(tp, "flange_ref")
        tb.parts["AgileX_flange_ref"] = Part("AgileX_flange_ref", interface.flange_ref(ip), name, rho, COLORS["flange"], "purchased", "AgileX 官方法蘭（依手冊圖建模，孔徑取最小值）")
        shape, lay = adapter_flange(ip, tp)
        adapter_name = "PX_adapter_flange"
    else:
        shape, lay = adapter_direct(ip, tp)
        adapter_name = "PX_adapter_direct"
        for pname, pshape in dowel_pins(ip, tp).items():
            tb.parts[pname] = Part(pname, pshape, "鋼（定位銷）", 7.85, COLORS["pin"], "purchased", "Ø4×6 定位銷；第二支伸出段為菱形")
    name, rho = _mat(tp, "adapter")
    tb.parts[adapter_name] = Part(adapter_name, shape, name, rho, COLORS["adapter"], "custom", f"{variant} 版底座")
    stack, lay2 = probe_stack(tp, lay["tube_seat_z"])
    name, rho = _mat(tp, "tube")
    tb.parts["PX_probe_tube"] = Part("PX_probe_tube", stack["tube"], name, rho, COLORS["tube"], "custom", "探針桿")
    name, rho = _mat(tp, "tip_insert")
    tb.parts["PX_tip_insert"] = Part("PX_tip_insert", stack["tip_insert"], name, rho, COLORS["tip_insert"], "custom", "針座（探針插座壓入孔待確認）")
    name, rho = _mat(tp, "probe_placeholder")
    tb.parts["probe_placeholder"] = Part("probe_placeholder", stack["probe"], name, rho, COLORS["probe"], "placeholder", "彈簧探針 + 插座佔位幾何（待選型）")
    tb.layout = {**lay, **lay2}
    return tb
