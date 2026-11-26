"""幾何驗證工具。每個檢查回傳 dict：{id, name, status: PASS|FAIL|WARN|INFO, detail, data}。"""

from __future__ import annotations

import math
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Pnt

from . import geom as g
from .params import URDF_DIR, get


def result(cid: str, name: str, ok: bool | None, detail: str, data: dict | None = None, warn: bool = False) -> dict:
    if ok is None:
        st = "INFO"
    elif ok:
        st = "PASS"
    else:
        st = "WARN" if warn else "FAIL"
    return {"id": cid, "name": name, "status": st, "detail": detail, "data": data or {}}


# ---------------------------------------------------------------- 基本幾何查詢


def cylinders(shape: cq.Shape, radius: float | None = None, tol: float = 1e-4, axis: str | None = None, zrange: tuple[float, float] | None = None) -> list[dict]:
    """列出圓柱面：半徑、軸上一點 p、軸方向 v、面中心 c。

    axis="z" 只取軸向（|v·z|≈1），axis="radial" 只取水平軸；zrange 以面中心的 z 過濾。
    """
    out = []
    for f in shape.Faces():
        s = BRepAdaptor_Surface(f.wrapped)
        if s.GetType() != GeomAbs_Cylinder:
            continue
        cy = s.Cylinder()
        r = cy.Radius()
        if radius is not None and abs(r - radius) > tol:
            continue
        loc, d = cy.Axis().Location(), cy.Axis().Direction()
        v = np.array([d.X(), d.Y(), d.Z()])
        v = v / np.linalg.norm(v)
        if axis == "z" and abs(abs(v[2]) - 1.0) > 1e-6:
            continue
        if axis == "radial" and abs(v[2]) > 1e-6:
            continue
        c = np.array(f.Center().toTuple())
        if zrange is not None and not (zrange[0] <= c[2] <= zrange[1]):
            continue
        out.append({"r": r, "p": np.array([loc.X(), loc.Y(), loc.Z()]), "v": v, "c": c})
    return out


def line_dist(p1: np.ndarray, v1: np.ndarray, p2: np.ndarray) -> float:
    w = p2 - p1
    return float(np.linalg.norm(w - np.dot(w, v1) * v1))


def _same_hole(a: dict, b: dict, tol: float = 1e-3, reach: float = 6.0) -> bool:
    """同一個孔：軸平行、共線，且面中心沿軸向相距不遠（排除同一直線上對面的孔）。"""
    if abs(abs(float(np.dot(a["v"], b["v"]))) - 1.0) > 1e-6:
        return False
    if line_dist(a["p"], a["v"], b["p"]) > tol:
        return False
    return abs(float(np.dot(b["c"] - a["c"], a["v"]))) < reach


def unique_holes(cyls: list[dict]) -> list[dict]:
    """合併屬於同一個孔的多個圓柱面（被其他特徵切開的孔）。"""
    holes: list[dict] = []
    for c in cyls:
        if not any(_same_hole(h, c) for h in holes):
            holes.append(c)
    return holes


def coaxial_match(holes_a: list[dict], holes_b: list[dict], reach: float = 12.0) -> tuple[float, float, int]:
    """對 holes_a 每個孔，在 holes_b 中找同側（面中心沿軸距 < reach）最接近的孔；回傳 (最大偏距 mm, 最大夾角 deg, 配對數)。"""
    worst_d, worst_ang, n = 0.0, 0.0, 0
    for a in holes_a:
        best = None
        for b in holes_b:
            if abs(float(np.dot(b["c"] - a["c"], a["v"]))) > reach and np.linalg.norm(b["c"] - a["c"]) > reach:
                continue
            ang = math.degrees(math.acos(min(1.0, abs(float(np.dot(a["v"], b["v"]))))))
            d = line_dist(b["p"], b["v"], a["p"])
            score = d + ang * 0.01
            if best is None or score < best[0]:
                best = (score, d, ang)
        if best is None:
            return float("inf"), float("inf"), n
        worst_d, worst_ang, n = max(worst_d, best[1]), max(worst_ang, best[2]), n + 1
    return worst_d, worst_ang, n


def min_distance(a: cq.Shape, b: cq.Shape) -> float:
    ext = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    ext.Perform()
    return ext.Value()


def point_distance(shape: cq.Shape, pts: np.ndarray) -> np.ndarray:
    out = np.empty(len(pts))
    for i, p in enumerate(pts):
        v = BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, p))).Vertex()
        ext = BRepExtrema_DistShapeShape(v, shape.wrapped)
        ext.Perform()
        out[i] = ext.Value()
    return out


def is_valid(shape: cq.Shape) -> bool:
    return BRepCheck_Analyzer(shape.wrapped).IsValid()


def bbox_overlap(a: cq.Shape, b: cq.Shape, pad: float = 0.01) -> bool:
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (
        A.xmax < B.xmin - pad or B.xmax < A.xmin - pad or A.ymax < B.ymin - pad or B.ymax < A.ymin - pad or A.zmax < B.zmin - pad or B.zmax < A.zmin - pad
    )


# ---------------------------------------------------------------- 檢查項目


def check_validity(parts: dict) -> dict:
    bad = [n for n, p in parts.items() if not is_valid(p.shape) or len(p.shape.Solids()) != 1]
    return result("G1", "實體有效（BRepCheck、單一實體）", not bad, "全部有效" if not bad else f"無效：{bad}", {"parts": list(parts)})


def check_interference(parts: dict, tol_mm3: float = 1e-3) -> dict:
    rows, worst = [], 0.0
    for (na, pa), (nb, pb) in combinations(parts.items(), 2):
        if not bbox_overlap(pa.shape, pb.shape):
            continue
        try:
            v = pa.shape.intersect(pb.shape).Volume()
        except Exception as exc:  # pragma: no cover - OCC 偶發
            rows.append({"a": na, "b": nb, "error": str(exc)})
            worst = float("inf")
            continue
        rows.append({"a": na, "b": nb, "common_mm3": round(v, 6)})
        worst = max(worst, v)
    ok = worst <= tol_mm3
    return result("G2", "零件兩兩無干涉（共同體積）", ok, f"最大共同體積 {worst:.2e} mm³（門檻 {tol_mm3} mm³），檢查 {len(rows)} 對", {"pairs": rows})


def check_coaxial(
    cid: str, name: str, a: cq.Shape, ra: float, b: cq.Shape, rb: float, expect: int,
    axis: str = "z", zrange: tuple[float, float] | None = None, tol: float = 0.01,
) -> dict:
    ha = unique_holes(cylinders(a, ra, axis=axis, zrange=zrange))
    hb = unique_holes(cylinders(b, rb, axis=axis))
    d, ang, n = coaxial_match(ha, hb)
    ok = len(ha) == expect and n == expect and d <= tol and ang <= 0.01
    return result(
        cid, name, ok,
        f"{n}/{expect} 個孔（A 側找到 {len(ha)}），最大軸線偏距 {d * 1000:.2f} µm、夾角 {ang:.4f}°（門檻 {tol} mm）",
        {"found_a": len(ha), "found_b": len(hb)},
    )


def check_tcp(tb, tp: dict) -> dict:
    probe = tb.parts["probe_placeholder"].shape
    vs = np.array([v.toTuple() for v in probe.Vertices()])
    tip = vs[vs[:, 2].argmax()]
    target = get(tp, "tcp_target_z")
    err = float(np.linalg.norm(tip - np.array([0, 0, target])))
    return result("T1", "TCP（針尖）位置", err < 1e-6, f"針尖 = ({tip[0]:.4f}, {tip[1]:.4f}, {tip[2]:.4f}) mm，目標 z = {target} mm", {"tip_mm": tip.tolist(), "tip_xyz_rpy_m": [0.0, 0.0, round(tip[2] / 1000.0, 6), 0.0, 0.0, 0.0]})


def check_flange_fit(ip: dict, tp: dict, tb) -> list[dict]:
    f, a = ip["flange"], tp["adapter_flange"]
    bore_min = get(f, "bore_d") + f["bore_tol"][0]
    flat_min = get(f, "flat_dist") + f["flat_tol"][0]
    rad = (bore_min - get(a, "spigot_d")) / 2.0
    flat = flat_min - get(a, "flat_dist")
    floor = get(a, "spigot_bottom_z") - get(f, "web_thickness")
    corner = get(a, "flat_corner_r") - get(f, "flat_corner_r")
    d = min_distance(tb.parts["PX_adapter_flange"].shape, tb.parts["AgileX_flange_ref"].shape)
    return [
        result("F1", "止口徑向間隙（最小孔 Ø40.02）", rad >= 0.01, f"{rad * 1000:.0f} µm", {"radial_clearance_mm": rad}),
        result("F2", "D 面間隙（最小 18.01）", flat >= 0.05, f"{flat * 1000:.0f} µm", {"flat_clearance_mm": flat}),
        result("F3", "止口底到杯底間隙", floor >= 0.5, f"{floor:.2f} mm（官方夾爪座同為 z=4.5）", {"floor_gap_mm": floor}),
        result("F4", "止口倒圓 ≥ 法蘭 R5", corner > 0, f"R{get(a, 'flat_corner_r')} vs R{get(f, 'flat_corner_r')}"),
        result("F5", "肩面貼合法蘭頂面", d < 1e-6, f"底座與法蘭最小距離 {d:.2e} mm（=0 表示接觸）"),
    ]


def check_direct_fit(ip: dict, tp: dict) -> list[dict]:
    a, out = tp["adapter_direct"], ip["j6_output"]
    m3 = out["m3_taps"]
    engage = 8.0 - get(a, "screw_web")  # M3×8
    plate_r = get(a, "plate_d") / 2.0
    cbore_in = get(m3, "pcd") / 2.0 - get(a, "cbore_d") / 2.0
    boss_r = get(tp, "boss.d") / 2.0
    protr = get(a, "pin_protrude")
    return [
        result("D1", "M3×8 吃入深度 < J6 孔深 5", engage <= get(m3, "depth") - 0.3, f"吃入 {engage:.1f} mm，孔深 {get(m3, 'depth')} mm"),
        result("D2", "底板不超出輸出端（避開殼體）", plate_r <= get(out, "outer_d") / 2.0, f"底板 R{plate_r} ≤ 輸出端 R{get(out, 'outer_d') / 2.0}"),
        result("D3", "沉孔與軸套讓位（內六角扳手）", cbore_in - boss_r >= 0.3, f"沉孔內緣 R{cbore_in:.2f} − 軸套 R{boss_r} = {cbore_in - boss_r:.2f} mm"),
        result("D4", "定位銷伸出 < J6 銷孔深 3", protr <= get(out, "pin_holes.depth") - 0.3, f"伸出 {protr} mm"),
    ]


def swept_profile(shapes: list[cq.Shape], dz: float = 0.25, tol: float = 0.01) -> tuple[np.ndarray, np.ndarray]:
    """繞 z 軸轉一圈的包絡：每個 z 區間 [b_k, b_k+1] 的最大半徑。

    三角網格與水平板片的交集是凸多邊形，其頂點 = 落在板片內的三角形頂點 + 三角形邊與上下邊界的交點；
    到 z 軸的距離是凸函數，最大值必在這些點上，所以只要算這兩類點即可（長圓柱側面也正確）。
    回傳 (邊界 b_k, r_max[k])。
    """
    tris = []
    for s in shapes:
        vs, ts = s.tessellate(tol, 0.1)
        if ts:
            V = np.array([v.toTuple() for v in vs])
            tris.append(V[np.array(ts)])
    T = np.vstack(tris)
    P = T.reshape(-1, 3)
    z0, z1 = P[:, 2].min(), P[:, 2].max()
    b = np.arange(math.floor(z0 / dz) * dz, z1 + dz, dz)
    n = len(b) - 1
    rmax = np.zeros(n)
    r = np.hypot(P[:, 0], P[:, 1])
    idx = np.clip(((P[:, 2] - b[0]) / dz).astype(int), 0, n - 1)
    np.maximum.at(rmax, idx, r)
    A = np.concatenate([T[:, 0], T[:, 1], T[:, 2]])
    B = np.concatenate([T[:, 1], T[:, 2], T[:, 0]])
    za, zb = A[:, 2], B[:, 2]
    lo, hi = np.minimum(za, zb), np.maximum(za, zb)
    for k in range(1, n):
        m = (lo < b[k]) & (hi > b[k])
        if not m.any():
            continue
        t = (b[k] - za[m]) / (zb[m] - za[m])
        q = A[m] + (B[m] - A[m]) * t[:, None]
        rk = np.hypot(q[:, 0], q[:, 1]).max()
        rmax[k - 1] = max(rmax[k - 1], rk)
        rmax[k] = max(rmax[k], rk)
    return b, rmax


def load_link5_in_link6() -> np.ndarray:
    import trimesh

    m = trimesh.load(str(URDF_DIR / "piper_x" / "meshes" / "link5.stl"), force="mesh")
    T = trimesh.transformations.euler_matrix(np.pi / 2, 0, 0, "sxyz")
    T[:3, 3] = [0, -0.035, 0]  # joint6 origin（piper_x_description.urdf）
    m.apply_transform(np.linalg.inv(T))
    return np.asarray(m.vertices) * 1000.0


def check_housing_clearance(tb, rotating: list[str], margin: float = 0.5) -> dict:
    """旋轉側零件（繞 J6 掃一圈）與不轉的 link5 網格頂點的最小間隙（涵蓋 J6 全行程）。"""
    edges, rmax = swept_profile([tb.parts[n].shape for n in rotating])
    V = load_link5_in_link6()
    r = np.hypot(V[:, 0], V[:, 1])
    z = V[:, 2]
    worst = math.inf
    worst_at = None
    for i in range(len(rmax)):
        if rmax[i] <= 0:
            continue
        zc0, zc1 = edges[i], edges[i + 1]
        # 頂點到此環帶（z∈[zc0,zc1]、r≤rmax）的距離
        dz = np.where(z < zc0, zc0 - z, np.where(z > zc1, z - zc1, 0.0))
        dr = np.maximum(r - rmax[i], 0.0)
        d = np.hypot(dz, dr)
        j = int(d.argmin())
        if d[j] < worst:
            worst, worst_at = float(d[j]), (float(r[j]), float(z[j]), float((zc0 + zc1) / 2))
    ok = worst >= margin
    return result(
        "C1", "旋轉側 ↔ J6 殼體（link5 網格）全行程間隙", ok,
        f"最小 {worst:.2f} mm（門檻 {margin} mm）；最近點 link5 r={worst_at[0]:.2f}, z={worst_at[1]:.2f}",
        {"min_gap_mm": worst, "parts": rotating},
    )


def collision_segments(tb, rotating: list[str], margin: float, fine_margin: float = 0.15, step_mm: float = 1.0) -> list[dict]:
    """由掃掠包絡產生 pcb_probe 工具檔格式的圓柱段（z ≥ 0 的部分；單位 m）。"""
    edges, rmax = swept_profile([tb.parts[n].shape for n in rotating])
    keep = edges[:-1] >= -1e-9
    e0, rm = edges[:-1][keep], rmax[keep]
    dz = edges[1] - edges[0]
    segs: list[list[float]] = []  # [z_from, z_to, r]
    for z, r in zip(e0, rm):
        if r <= 0:
            continue
        if segs and abs(r - segs[-1][2]) <= step_mm and abs(segs[-1][1] - z) < 1e-6:
            segs[-1][1] = z + dz
            segs[-1][2] = max(segs[-1][2], r)
        else:
            segs.append([z, z + dz, r])
    out = []
    for i, (z0, z1, r) in enumerate(segs):
        m = fine_margin if r < 2.0 else margin
        out.append(
            {"name": f"seg{i}", "radius": round(float(r + m) / 1000.0, 4), "z_from": round(float(z0) / 1000.0, 4), "z_to": round(float(z1) / 1000.0, 4)}
        )
    return out


def check_phase2_envelope(tb, rotating: list[str], phase2_tool: dict) -> dict:
    edges, rmax = swept_profile([tb.parts[n].shape for n in rotating])
    exceed = []
    for i in range(len(rmax)):
        zc = (edges[i] + edges[i + 1]) / 2.0
        if zc < 0 or rmax[i] <= 0:
            continue
        r2 = 0.0
        for s in phase2_tool["segments"]:
            if s["z_from"] * 1000 <= zc <= s["z_to"] * 1000:
                r2 = max(r2, s["radius"] * 1000)
        if rmax[i] > r2 + 0.05:
            exceed.append((round(zc, 2), round(rmax[i], 2), round(r2, 2)))
    if not exceed:
        return result("E1", "是否落在第二階段碰撞模型內", True, "全部在 tools/probe_demo.yaml 的圓柱段內")
    # 摘要成區間
    spans = []
    for zc, r, r2 in exceed:
        if spans and zc - spans[-1]["z1"] <= 0.3:
            spans[-1]["z1"] = zc
            spans[-1]["r_max"] = max(spans[-1]["r_max"], r)
        else:
            spans.append({"z0": zc, "z1": zc, "r_max": r, "phase2_r": r2})
    txt = "；".join(f"z {s['z0']:.1f}–{s['z1']:.1f} mm 實際 R{s['r_max']:.1f} > 演示模型 R{s['phase2_r']:.1f}" for s in spans)
    return result("E1", "是否落在第二階段碰撞模型內", False, txt, {"spans": spans}, warn=True)


def check_flange_vs_mesh(ip: dict, flange_local: cq.Shape, n: int = 400) -> dict:
    import trimesh

    m = trimesh.load(str(URDF_DIR / "piper_x" / "meshes" / "flange.stl"), force="mesh")
    m.apply_scale(1000.0)
    pts, _ = trimesh.sample.sample_surface(m, n, seed=0)
    d = point_distance(flange_local, np.asarray(pts))
    vol_rel = (g.volume(flange_local) - m.volume) / m.volume
    p95 = float(np.percentile(d, 95))
    ok = abs(vol_rel) < 0.01 and p95 < 0.1
    return result(
        "M1", "官方法蘭模型 vs flange.stl 網格", ok,
        f"體積差 {vol_rel * 100:+.3f}%；表面取樣 {n} 點距離 p95 {p95 * 1000:.0f} µm、最大 {d.max():.3f} mm（倒角 C0.5/C0.2 未建模、孔取最小值）",
        {"volume_model_mm3": g.volume(flange_local), "volume_mesh_mm3": float(m.volume), "dist_p95_mm": p95, "dist_max_mm": float(d.max())},
    )


def _mesh_circles(stl: Path, z: float, transform=None) -> list[tuple[float, float, float]]:
    """網格在高度 z 的切面中可擬合成圓的小迴圈：(cx, cy, d)。"""
    import trimesh
    from trimesh.intersections import mesh_plane

    m = trimesh.load(str(stl), force="mesh")
    if transform is not None:
        m.apply_transform(transform)
    m.apply_scale(1000.0)
    segs = mesh_plane(m, [0, 0, 1], [0, 0, z])
    parent: dict = {}

    def key(p):
        return (round(p[0], 4), round(p[1], 4))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for s in segs:
        a, b = key(s[0]), key(s[1])
        parent.setdefault(a, a)
        parent.setdefault(b, b)
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    groups: dict = {}
    for s in segs:
        groups.setdefault(find(key(s[0])), []).extend([s[0][:2], s[1][:2]])
    out = []
    for pts in groups.values():
        p = np.array(pts)
        A = np.c_[2 * p[:, 0], 2 * p[:, 1], np.ones(len(p))]
        c = np.linalg.lstsq(A, (p**2).sum(1), rcond=None)[0]
        r = math.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)
        dist = np.hypot(p[:, 0] - c[0], p[:, 1] - c[1])
        if np.abs(dist - r).max() < 0.05 and r < 5:
            # 切面點落在多邊形弦上（在圓內），取外接半徑 = 網格頂點所在的圓，抵銷弦高誤差
            out.append((float(c[0]), float(c[1]), 2 * float(dist.max())))
    return out


def check_interface_vs_mesh(ip: dict) -> list[dict]:
    """介面參數（孔位、孔徑）與官方網格切面比對。"""
    import trimesh

    res = []
    out, hs = ip["j6_output"], ip["j6_housing"]
    circ6 = _mesh_circles(URDF_DIR / "piper_x" / "meshes" / "link6.stl", -0.3)
    T = trimesh.transformations.euler_matrix(np.pi / 2, 0, 0, "sxyz")
    T[:3, 3] = [0, -0.035, 0]
    circ5 = _mesh_circles(URDF_DIR / "piper_x" / "meshes" / "link5.stl", -2.0, np.linalg.inv(T))

    def match(cid, name, circles, pat, d_key):
        want = [g.polar(get(pat, "pcd") / 2.0, p) for p in g.pattern(get(pat, "phi0"), pat["step"], pat["count"])]
        d_want = get(pat, d_key)
        worst_p, worst_d = 0.0, 0.0
        for w in want:
            best = min(circles, key=lambda c: math.hypot(c[0] - w.x, c[1] - w.y))
            worst_p = max(worst_p, math.hypot(best[0] - w.x, best[1] - w.y))
            worst_d = max(worst_d, abs(best[2] - d_want))
        ok = worst_p < 0.02 and worst_d < 0.03
        return result(cid, name, ok, f"{len(want)} 孔：位置最大偏差 {worst_p * 1000:.1f} µm、孔徑偏差 {worst_d * 1000:.0f} µm", {"pattern_pcd": get(pat, "pcd")})

    res.append(match("M2", "輸出端 6×M3（PCD27）vs link6 網格", circ6, out["m3_taps"], "drill_d"))
    res.append(match("M3", "輸出端 3×Ø4 銷孔（PCD24.25）vs link6 網格", circ6, out["pin_holes"], "d"))
    res.append(match("M4", "殼體 6×M3（PCD50）vs link5 網格", circ5, hs["m3_taps"], "drill_d"))
    res.append(match("M5", "殼體 2×Ø3 定位孔（PCD50）vs link5 網格", circ5, hs["dowel_holes"], "d"))
    return res


def check_manual_relations(ip: dict) -> dict:
    """手冊 MX55 標註的相對角度 vs 參數檔中的絕對角度（存在某一個輸出端 M3 讓所有關係同時成立）。"""
    rel = ip["relations_manual"]
    out_m3 = ip["j6_output"]["m3_taps"]
    pats = {
        "housing_m3_minus_output_m3": ip["j6_housing"]["m3_taps"],
        "housing_dowel_minus_output_m3": ip["j6_housing"]["dowel_holes"],
        "output_pin_minus_output_m3": ip["j6_output"]["pin_holes"],
        "housing_screw_minus_output_m3": ip["j6_housing"]["assembly_screws"],
    }

    def angdist(a, b):
        return abs((a - b + 180.0) % 360.0 - 180.0)

    best = None
    for ref in g.pattern(get(out_m3, "phi0"), out_m3["step"], out_m3["count"]):
        errs = {}
        for k, pat in pats.items():
            target = ref + rel[k]
            errs[k] = min(angdist(target, p) for p in g.pattern(get(pat, "phi0"), pat["step"], pat["count"]))
        worst = max(errs.values())
        if best is None or worst < best[0]:
            best = (worst, ref, errs)
    ok = best[0] < 0.05
    return result("M6", "手冊相對角度（11.87°/3.13°/30°/18.13°）一致", ok, f"以輸出端 M3 @ {best[1]:.2f}° 為基準，最大角度差 {best[0]:.3f}°", {"errors_deg": best[2]})


def check_mass(tb, payload_kg: float = 1.5) -> dict:
    rows = []
    total_m, mz = 0.0, 0.0
    for n, p in tb.parts.items():
        if p.kind == "reference":
            continue
        c = p.shape.Center()  # 以體積為權重的質心（均質）
        m = p.mass_g
        rows.append({"part": n, "material": p.material, "volume_cm3": round(p.volume_mm3 / 1000.0, 3), "mass_g": round(m, 1), "com_z_mm": round(c.z, 2)})
        total_m += m
        mz += m * c.z
    com = mz / total_m if total_m else 0.0
    ok = total_m / 1000.0 < payload_kg
    return result("W1", "質量與負載", ok, f"末端總質量 {total_m:.1f} g（不含螺絲、線材），質心 z = {com:.1f} mm；負載上限 {payload_kg} kg（MX5）", {"parts": rows, "total_g": total_m, "com_z_mm": com})


def check_step_roundtrip(files: dict[str, Path], parts: dict) -> dict:
    rows, ok = [], True
    for name, path in files.items():
        shp = cq.importers.importStep(str(path)).val()
        v0 = g.volume(parts[name].shape)
        v1 = g.volume(shp)
        good = is_valid(shp) and abs(v1 - v0) <= 1e-6 * max(1.0, v0)
        ok &= good
        rows.append({"part": name, "file": path.name, "volume_model": round(v0, 4), "volume_step": round(v1, 4), "valid": good})
    return result("S1", "STEP 匯出後重讀（有效、體積一致）", ok, f"{len(rows)} 個檔案", {"files": rows})


def check_assembly_step(path: Path, n_expected: int, total_volume: float) -> dict:
    shp = cq.importers.importStep(str(path))
    solids = [s for o in shp.vals() for s in o.Solids()]
    vol = sum(g.volume(s) for s in solids)
    ok = len(solids) == n_expected and abs(vol - total_volume) <= 1e-6 * total_volume
    return result("S2", "組合件 STEP 重讀", ok, f"{path.name}：{len(solids)}/{n_expected} 個實體，總體積差 {vol - total_volume:+.4f} mm³")


# ---------------------------------------------------------------- 夾爪、螺釘嚙合、座標系


def check_gripper_vs_flange(ip: dict) -> dict:
    """官方夾爪網格（gripper_base.stl）的止口與徑向攻牙孔 vs 法蘭參數：兩個官方網格互相印證。"""
    import trimesh
    from trimesh.intersections import mesh_plane

    gr, f = ip["gripper"], ip["flange"]
    seat = get(gr, "spigot_bottom_z")
    m = trimesh.load(str(URDF_DIR / "agx_gripper" / "meshes" / "gripper_base.stl"), force="mesh")
    m.apply_scale(1000.0)
    # 徑向孔 z 範圍：在 45° 對角線附近的壁內是否有切面點
    zs = np.arange(0.5, 5.75, 0.05)
    hole_z = []
    for z in zs:
        P = mesh_plane(m, [0, 0, 1], [0, 0, z]).reshape(-1, 3)
        r = np.hypot(P[:, 0], P[:, 1])
        a = np.degrees(np.arctan2(P[:, 1], P[:, 0]))
        if ((r > 12.5) & (r < 19.5) & (np.abs((a % 90) - 45) < 8)).any():
            hole_z.append(z)
    hz = (min(hole_z) + max(hole_z)) / 2.0 + seat if hole_z else float("nan")
    hd = (max(hole_z) - min(hole_z)) if hole_z else float("nan")
    # 孔的方位：壁內網格頂點到「過軸心、方位 φ、高度 hz 的水平線」的距離 ≈ 孔半徑者最多的 φ
    V = np.asarray(m.vertices)
    rv = np.hypot(V[:, 0], V[:, 1])
    W = V[(rv > 11.8) & (rv < 20.2) & (V[:, 2] > 0.5) & (V[:, 2] < 4.5)] - np.array([0, 0, hz - seat])
    r_hole = get(gr, "radial_taps.drill_d") / 2.0
    phis = np.arange(0.0, 360.0, 0.5)
    score = []
    for p in phis:
        u = np.array([math.cos(math.radians(p)), math.sin(math.radians(p)), 0.0])
        t = W @ u
        d = np.linalg.norm(W - np.outer(t, u), axis=1)
        score.append(int(((np.abs(d - r_hole) < 0.03) & (t > 0)).sum()))
    score = np.array(score)
    centers: list[float] = []
    for i in np.argsort(score)[::-1]:
        if all(abs((phis[i] - c + 180) % 360 - 180) > 20 for c in centers):
            centers.append(float(phis[i]))
        if len(centers) == 4:
            break
    centers.sort()
    want = g.pattern(get(f, "radial_holes.phi0"), f["radial_holes"]["step"], f["radial_holes"]["count"])
    dphi = max(min(abs((c - w + 180) % 360 - 180) for w in want) for c in centers)
    # 止口外徑、D 面、長度
    P = mesh_plane(m, [0, 0, 1], [0, 0, 4.0]).reshape(-1, 3)
    rr = np.hypot(P[:, 0], P[:, 1])
    od = 2 * rr.max()
    flat = -P[:, 0].min()
    zmin = m.bounds[0, 2] + seat
    dz = abs(hz - get(f, "radial_holes.z"))
    ok = dz < 0.1 and dphi < 1.0 and abs(od - get(f, "bore_d")) < 0.1 and abs(flat - get(f, "flat_dist")) < 0.1 and abs(zmin - seat) < 0.05
    return result(
        "M7", "官方夾爪止口 / 徑向孔 vs 法蘭模型", ok,
        f"夾爪徑向孔 z={hz:.2f}（法蘭 {get(f, 'radial_holes.z')}）、孔高 {hd:.2f}、方位偏差 {dphi:.2f}°；止口 Ø{od:.2f}、D 面 {flat:.2f}、底 z={zmin:.2f}",
        {"hole_z": hz, "hole_height": hd, "hole_phi": centers, "spigot_od": od, "flat": flat, "spigot_bottom_z": zmin},
    )


def check_engagement(ip: dict, tp: dict) -> list[dict]:
    """各螺釘有效嚙合長度（鋼螺絲 / 鋁母材建議 ≥ 1.5d = 4.5 mm）。"""
    f = ip["flange"]
    out_depth = get(ip, "j6_output.m3_taps.depth")
    web = get(f, "web_thickness")
    wall = (get(f, "outer_d") - get(f, "bore_d")) / 2.0
    e1 = 8.0 - web  # 官方法蘭 → J6：M3×8 沉頭（全長含頭）
    e2 = 14.0 - wall  # 工具 → 法蘭：M3×14 沉頭徑向
    tap2 = get(tp, "adapter_flange.radial_tap_depth")
    e3 = 8.0 - get(tp, "adapter_direct.screw_web")  # direct：M3×8 內六角
    e4 = (get(tp, "boss.d") - get(tp, "tube.od")) / 2.0  # 止付螺絲穿過軸套壁
    return [
        result("E2", "嚙合：法蘭→J6（M3×8 沉頭，官方）", 4.5 <= e1 <= out_depth - 0.3, f"{e1:.1f} mm（J6 螺紋深 {out_depth}；底板厚 {web}）"),
        result("E3", "嚙合：工具→法蘭（M3×14 沉頭，徑向）", e2 >= 4.5 and e2 <= tap2 - 0.5, f"{e2:.1f} mm 吃入底座（法蘭壁 {wall:.1f}；底座攻牙深 {tap2}）"),
        result("E4", "嚙合：direct 底座→J6（M3×8 內六角）", 4.5 <= e3 <= out_depth - 0.3, f"{e3:.1f} mm（J6 螺紋深 {out_depth}）"),
        result("E5", "嚙合：探針桿止付螺絲（M3）", e4 >= 3.0, f"軸套壁 {e4:.1f} mm（止付螺絲只承受夾持力）"),
    ]


def check_frames(ip: dict, tb_layout: dict | None = None) -> list[dict]:
    from . import frames

    mdh = ip["ros_frame"]["sdk_mdh"]["value"]
    cmp = frames.compare_urdf_sdk(mdh)
    T = cmp["T_link6_sdkflange"]
    rot_err = float(np.abs(T[:3, :3] - np.eye(3)).max())
    off = T[:3, 3] * 1000.0
    ok = cmp["max_dev"] < 1e-6 and rot_err < 1e-6
    ch = frames.piper_x_chain()
    T0 = ch.fk([0.0] * 6)
    axis = frames.joint6_axis_in_link6()
    res = [
        result(
            "R1", "URDF link6 vs SDK（pyAgxArm）法蘭座標", ok,
            f"{cmp['n']} 組隨機姿態：兩者只差常數平移 ({off[0]:+.3f}, {off[1]:+.3f}, {off[2]:+.3f}) mm、姿態相同（殘差 {cmp['max_dev']:.1e}）",
            {"offset_mm": off.tolist(), "rot_err": rot_err, "max_dev": cmp["max_dev"]},
        ),
        result(
            "R2", "J6 末端參考座標（零位）", abs(abs(axis[2]) - 1.0) < 1e-9,
            f"joint6 軸 = link6 {axis}；q=0 時 link6 原點在 base_link ({T0[0, 3] * 1000:.2f}, {T0[1, 3] * 1000:.2f}, {T0[2, 3] * 1000:.2f}) mm，z 軸 ({T0[0, 2]:.4f}, {T0[1, 2]:.4f}, {T0[2, 2]:.4f})",
            {"T_base_link6_q0": T0.tolist(), "chain": [j["name"] for j in ch.joints]},
        ),
    ]
    return res
