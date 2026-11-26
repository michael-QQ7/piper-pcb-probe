"""帶尺寸的工程示意圖（matplotlib 2D；非加工圖）。

尺寸顏色代表來源可信度：黑 = 手冊標註、藍 = 官方網格量得、綠 = 本設計、紅 = 待確認。
剖面輪廓直接取自 3D 模型（平面 ∩ 實體），俯視圖由參數繪製；兩者都隨參數檔更新。
"""

from __future__ import annotations

import math
from pathlib import Path

import cadquery as cq
import numpy as np

from . import geom as g
from . import interface
from .params import get, status

COL = {"manual": "#111111", "mesh": "#1f5fbf", "code": "#7a3fbf", "design": "#1a8a3a", "pending": "#d62728"}
LEGEND = [("手冊標註", "manual"), ("官方網格量得", "mesh"), ("官方原始碼", "code"), ("本設計", "design"), ("待確認", "pending")]


def _setup():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "Microsoft YaHei", "PingFang TC", "Noto Sans CJK TC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["svg.fonttype"] = "none"
    return plt


def _c(tree: dict, key: str) -> str:
    return COL.get(status(tree, key), COL["manual"])


# ---------------------------------------------------------------- 標註工具


def dim_lin(ax, p0, p1, offset, text, color, fs=8, ext=True):
    """兩點間的線性尺寸；offset 為垂直於量測方向的偏移（mm，可正可負）。"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-12)
    a, b = p0 + n * offset, p1 + n * offset
    if ext:
        for p, q in ((p0, a), (p1, b)):
            ax.plot([p[0], q[0] + n[0] * 1.0 * np.sign(offset or 1)], [p[1], q[1] + n[1] * 1.0 * np.sign(offset or 1)], lw=0.4, color=color)
    ax.annotate("", xy=a, xytext=b, arrowprops=dict(arrowstyle="<|-|>", color=color, lw=0.7, shrinkA=0, shrinkB=0, mutation_scale=7))
    m = (a + b) / 2 + n * 1.2 * np.sign(offset or 1)
    ang = math.degrees(math.atan2(d[1], d[0]))
    if ang > 90 or ang < -90:
        ang += 180
    ax.text(m[0], m[1], text, color=color, fontsize=fs, ha="center", va="center", rotation=ang, bbox=dict(fc="white", ec="none", pad=0.4, alpha=0.85))


def leader(ax, p, q, text, color, fs=8, ha="left"):
    ax.annotate(text, xy=p, xytext=q, color=color, fontsize=fs, ha=ha, va="center",
                arrowprops=dict(arrowstyle="-|>", color=color, lw=0.6, mutation_scale=6), bbox=dict(fc="white", ec="none", pad=0.3, alpha=0.9))


def circle(ax, r, c=(0, 0), **kw):
    t = np.linspace(0, 2 * np.pi, 361)
    ax.plot(c[0] + r * np.cos(t), c[1] + r * np.sin(t), **kw)


def section_polys(shape: cq.Shape, normal=(0, 1, 0), origin=(0, 0, 0)):
    """平面截實體的剖面三角形（回傳 2D：x 與 z）。"""
    plane = cq.Face.makePlane(600, 600, basePnt=cq.Vector(*origin), dir=cq.Vector(*normal))
    sec = shape.intersect(plane)
    tris = []
    for f in sec.Faces():
        vs, ts = f.tessellate(0.02, 0.1)
        V = np.array([v.toTuple() for v in vs])
        for t in ts:
            tris.append(V[list(t)][:, [0, 2]])
    edges = []
    for e in sec.Edges():
        pts = np.array([e.positionAt(t).toTuple() for t in np.linspace(0, 1, 40)])
        edges.append(pts[:, [0, 2]])
    return tris, edges


def draw_section(ax, shape, fc, ec="#222222", hatch=None, alpha=1.0):
    from matplotlib.collections import PolyCollection

    tris, edges = section_polys(shape)
    if tris:
        ax.add_collection(PolyCollection(tris, facecolors=fc, edgecolors="none", alpha=alpha, hatch=hatch))
    for e in edges:
        ax.plot(e[:, 0], e[:, 1], color=ec, lw=0.6)


def legend(ax, x, y, dy=4.0, fs=7):
    for i, (txt, k) in enumerate(LEGEND):
        ax.plot([x, x + 4], [y - i * dy] * 2, color=COL[k], lw=2)
        ax.text(x + 5.5, y - i * dy, txt, color=COL[k], fontsize=fs, va="center")


def title_block(fig, title, sub):
    fig.text(0.01, 0.985, title, fontsize=13, va="top", weight="bold")
    fig.text(0.01, 0.955, sub, fontsize=8.5, va="top", color="#444444")


# ---------------------------------------------------------------- 圖 1：J6 末端安裝介面


def draw_j6_interface(ip: dict, path: Path) -> None:
    plt = _setup()
    out, hs, f, gr = ip["j6_output"], ip["j6_housing"], ip["flange"], ip["gripper"]
    fig = plt.figure(figsize=(16.5, 9.0), dpi=150)
    title_block(fig, "PiPER X J6 末端安裝介面（示意圖，非加工圖）",
                "從工具側（+z）看向手臂；joint6 = 0；座標 = URDF link6（原點 = J6 輸出端安裝面中心）；單位 mm；角度 φ 自 +x 逆時針。"
                "來源：PiPER X 用户手册(CN) p55 圖 + agx_arm_urdf 網格（680fa92）。")
    ax = fig.add_axes([0.01, 0.04, 0.55, 0.87])
    ax.set_aspect("equal")
    ax.axis("off")
    from matplotlib.patches import Circle, Wedge

    R57, R44, R38 = get(hs, "outer_d") / 2, get(hs, "bore_d") / 2, get(out, "outer_d") / 2
    ax.add_patch(Wedge((0, 0), R57, 0, 360, width=R57 - R44, fc="#e3e6ea", ec="#555555", lw=0.8))
    ax.add_patch(Circle((0, 0), R38, fc="#c9d3e0", ec="#333333", lw=0.9))
    ax.text(0, -R57 - 2.0, "殼體端面（link5，不轉）", ha="center", fontsize=8, color="#555555")
    ax.text(0, 3.0, "輸出端（link6，隨 J6 轉）", ha="center", fontsize=8, color="#333355")

    def holes(pat, R=None, label=None, fc="white", key_d="d"):
        d = get(pat, key_d) if key_d in pat else get(pat, "drill_d")
        pcd = get(pat, "pcd")
        circle(ax, pcd / 2, ls=(0, (8, 3, 1, 3)), lw=0.5, color="#888888")
        pts = []
        for p in g.pattern(get(pat, "phi0"), pat["step"], pat["count"]):
            q = g.polar(pcd / 2, p)
            ax.add_patch(Circle((q.x, q.y), d / 2, fc=fc, ec="#111111", lw=0.7))
            pts.append((p, q))
        return pts

    m3o = holes(out["m3_taps"], key_d="drill_d")
    pino = holes(out["pin_holes"], fc="#fff3c4")
    m3h = holes(hs["m3_taps"], key_d="drill_d")
    dwh = holes(hs["dowel_holes"], fc="#fff3c4")
    for p in g.pattern(get(hs["assembly_screws"], "phi0"), hs["assembly_screws"]["step"], hs["assembly_screws"]["count"]):
        q = g.polar(get(hs["assembly_screws"], "pcd") / 2, p)
        ax.add_patch(Circle((q.x, q.y), 1.85, fc="#d0d0d0", ec="#888888", lw=0.5, ls="--"))
    # 座標軸
    ax.annotate("", xy=(14, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="#c0392b", lw=1.3))
    ax.annotate("", xy=(0, 14), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="#27ae60", lw=1.3))
    ax.text(14.6, -0.8, "x (link6)", color="#c0392b", fontsize=8)
    ax.text(0.6, 14.6, "y", color="#27ae60", fontsize=8)
    ax.text(-1.4, -1.6, "z⊙", color="#2c3e50", fontsize=8)
    # 直徑
    dim_lin(ax, (-R57, 0), (R57, 0), -R57 - 4.5, "Ø57（R28.5）", _c(hs, "outer_d"))
    dim_lin(ax, (-R44, 0), (R44, 0), -R57 - 9.5, "Ø44 殼體內孔", _c(hs, "bore_d"))
    dim_lin(ax, (-R38, 0), (R38, 0), -R57 - 14.0, "Ø38 輸出端", _c(out, "outer_d"))
    # 孔群標註
    p, q = m3o[0]
    leader(ax, (q.x, q.y), (34, 30), "6×M3 ↓5，PCD 27\nφ = 18.12° + 60°·k", _c(out["m3_taps"], "pcd"))
    p, q = pino[0]
    leader(ax, (q.x, q.y), (34, -24), "3×Ø4 ↓3（其下 Ø5），PCD 24.25\nφ = -11.87° + 120°·k；公差待確認", _c(out["pin_holes"], "d"))
    p, q = m3h[0]
    leader(ax, (q.x, q.y), (34, 40), "6×M3 ↓5，PCD 50（殼體）\nφ = 30° + 60°·k", _c(hs["m3_taps"], "pcd"))
    p, q = dwh[0]
    leader(ax, (q.x, q.y), (-62, 38), "2×Ø3 +0.01/+0.03 ↓3.5，PCD 50\nφ = 75°、255°", _c(hs["dowel_holes"], "d"), ha="left")
    leader(ax, tuple(g.polar(26.5, 120).toTuple()[:2]), (-62, 22), "殼體自身沉頭螺絲 PCD 約 53\nφ = 0° + 60°·k（避讓參考）", COL["mesh"], ha="left")
    # 角度標註（φ 從 +x）
    for (p, q), rr, col in ((m3o[0], 9.0, _c(out["m3_taps"], "phi0")), (pino[0], 7.0, _c(out["pin_holes"], "phi0"))):
        t = np.radians(np.linspace(0, p, 30))
        ax.plot(rr * np.cos(t), rr * np.sin(t), color=col, lw=0.6)
        ax.text(rr * 1.25 * math.cos(math.radians(p / 2)), rr * 1.25 * math.sin(math.radians(p / 2)), f"{p:.2f}°", color=col, fontsize=7, ha="center")
    ax.set_xlim(-66, 66)
    ax.set_ylim(-48, 52)
    legend(ax, -64, -30)

    # 右：側視（z 疊層，y = 0 剖面）
    bx = fig.add_axes([0.53, 0.30, 0.46, 0.60])
    bx.set_aspect("equal")
    bx.axis("off")
    bx.set_title("y = 0 剖面（殼體、輸出端、官方法蘭；法蘭以自身座標 D 面朝 -x 繪製）", fontsize=9)
    flange_loc = interface.flange_ref_local(ip)
    draw_section(bx, interface.j6_housing_ref(ip), "#e3e6ea")
    draw_section(bx, interface.j6_output_ref(ip), "#c9d3e0")
    draw_section(bx, flange_loc, "#b7bcc4")
    bx.text(-25, -5.5, "殼體（不轉）", fontsize=7.5, color="#555555", ha="center")
    bx.text(0, -5.0, "輸出端（link6）", fontsize=7.5, color="#333355", ha="center")
    H, web = get(f, "height"), get(f, "web_thickness")
    zf_h = get(hs, "face_z")
    bx.plot([-44, 44], [0, 0], color="#c0392b", lw=0.5, ls="--")
    bx.text(-44.5, 0.3, "z = 0（link6 安裝面）", color="#c0392b", fontsize=7.5, ha="right", va="bottom")
    bx.plot([-44, -28.5], [zf_h] * 2, color=COL["mesh"], lw=0.5)
    bx.text(-44.5, zf_h - 0.3, f"z = {zf_h}（殼體端面）", color=COL["mesh"], fontsize=7.5, ha="right", va="top")
    dim_lin(bx, (33, 0), (33, H), -3.5, f"{H} 法蘭厚", _c(f, "height"))
    dim_lin(bx, (40, 0), (40, web), -3.5, f"{web}", _c(f, "web_thickness"))
    dim_lin(bx, (-14, web), (-14, H), 0, f"{get(f, 'bore_depth')}", _c(f, "bore_depth"), ext=False)
    dim_lin(bx, (-20, H), (20, H), 5.0, "Ø40 +0.02/+0.04", _c(f, "bore_d"))
    dim_lin(bx, (-28.5, H), (28.5, H), 10.0, "Ø57", _c(f, "outer_d"))
    rz = get(f, "radial_holes.z")
    bx.plot([-28.5, -44], [rz] * 2, color=COL["mesh"], lw=0.5, ls=":")
    bx.text(-44.5, rz, f"徑向孔 z={rz}（夾爪網格 6.98）", color=COL["mesh"], fontsize=7, ha="right", va="center")
    sz = get(gr, "spigot_bottom_z")
    bx.plot([-17, 17], [sz] * 2, color=COL["mesh"], lw=0.8, ls="--")
    bx.plot([17, 44], [sz, sz], color=COL["mesh"], lw=0.4, ls=":")
    bx.text(44.5, sz, f"官方夾爪止口底 z={sz}", color=COL["mesh"], fontsize=7, va="center")
    bx.set_xlim(-72, 66)
    bx.set_ylim(-11, 24)
    fig.text(0.54, 0.25, "限位螺栓 M3×4（頭徑 4.5，手冊 p17）裝在殼體 PCD50 的一個 M3 孔，頭部進入法蘭底面 R22–R27.75 弧槽（槽深 4：網格）。"
             "\n安裝在哪個孔、螺栓頭高：待確認。", color=COL["pending"], fontsize=8, va="top")
    fig.text(0.54, 0.18, "輸出端面比殼體端面高 0.78 mm（網格）；Ø4 銷孔深 3 後轉 Ø5（網格）；M3 全徑深約 5.3（網格，手冊 ↓5 為螺紋深）。"
             "\nlink6 網格頂面相對 link6 傾斜 0.32°（約 ±0.17 mm），屬網格誤差或真實偏差未知，TCP 需實物標定。", color=COL["mesh"], fontsize=8, va="top")
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path.with_suffix(".png"))
    fig.savefig(path.with_suffix(".svg"))
    plt.close(fig)


# ---------------------------------------------------------------- 圖 2：官方法蘭


def draw_flange(ip: dict, path: Path) -> None:
    plt = _setup()
    f = ip["flange"]
    from matplotlib.patches import Circle

    fig = plt.figure(figsize=(16.5, 8.2), dpi=150)
    title_block(fig, "AgileX 官方法蘭（示意圖，非加工圖）",
                "法蘭自身座標：原點 = 底面中心（貼 J6 輸出端），z 朝工具，D 面法向 = -x（180°）。尺寸依 PiPER X 手冊 p56 法蘭圖；藍色為手冊未標、由官方 flange.stl 量得。")
    loc = interface.flange_ref_local(ip)
    R = get(f, "outer_d") / 2
    # 俯視（工具側）
    ax = fig.add_axes([0.0, 0.03, 0.36, 0.86])
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(Circle((0, 0), R, fc="#d5d9de", ec="#222222", lw=0.9))
    sk = interface.flange_ref_local(ip).intersect(cq.Face.makePlane(200, 200, basePnt=cq.Vector(0, 0, 8.0), dir=cq.Vector(0, 0, 1)))
    for e in sk.Edges():
        pts = np.array([e.positionAt(t).toTuple() for t in np.linspace(0, 1, 60)])
        ax.plot(pts[:, 0], pts[:, 1], color="#222222", lw=0.8)
    ax.add_patch(Circle((0, 0), get(f, "bore_d") / 2 - 0.05, fc="#f4f6f8", ec="none", zorder=0.5))
    c = f["csk_holes"]
    circle(ax, get(c, "pcd") / 2, ls=(0, (8, 3, 1, 3)), lw=0.5, color="#888888")
    for p in g.pattern(get(c, "phi0"), c["step"], c["count"]):
        q = g.polar(get(c, "pcd") / 2, p)
        ax.add_patch(Circle((q.x, q.y), get(c, "csk_d") / 2, fc="white", ec="#333333", lw=0.6))
        ax.add_patch(Circle((q.x, q.y), get(c, "d") / 2, fc="#f4f6f8", ec="#333333", lw=0.6))
    r = f["radial_holes"]
    for p in g.pattern(get(r, "phi0"), r["step"], r["count"]):
        a, b = g.polar(R - 0.2, p), g.polar(R + 3.5, p)
        ax.annotate("", xy=(a.x, a.y), xytext=(b.x, b.y), arrowprops=dict(arrowstyle="-|>", color=COL["mesh"], lw=0.9))
    dim_lin(ax, (-R, 0), (R, 0), -R - 4, "Ø57 0/-0.02", _c(f, "outer_d"))
    dim_lin(ax, (-get(f, "flat_dist"), 0), (0, 0), 6.5, "18 +0.01/+0.03", _c(f, "flat_dist"))
    q = g.polar(get(c, "pcd") / 2, get(c, "phi0"))
    leader(ax, (q.x, q.y), (16, 40), "6×Ø3.4 沉頭 Ø6.72×90°\nPCD 27 ±0.02（M3×8 沉頭鎖 J6）", _c(c, "d"))
    leader(ax, (0, -20), (-48, -38), "杯孔 Ø40 +0.02/+0.04 深 7\nD 面交角 R5", _c(f, "bore_d"))
    q = g.polar(R + 3.5, 45)
    leader(ax, (q.x, q.y), (12, -44), "4×Ø3.4 ↓10 徑向沉頭 Ø6.72×90°\nφ = 45° + 90°·k、z = 7（網格）", _c(r, "phi0"))
    ax.annotate("", xy=(-12, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="#c0392b", lw=1.0))
    ax.text(-12.5, 1.2, "D 面法向", color="#c0392b", fontsize=7)
    ax.set_xlim(-50, 50)
    ax.set_ylim(-50, 48)
    ax.set_title("俯視（工具側，z = 8 切面）", fontsize=9)

    # 底視（限位槽）
    bx = fig.add_axes([0.33, 0.03, 0.33, 0.86])
    bx.set_aspect("equal")
    bx.axis("off")
    bx.add_patch(Circle((0, 0), R, fc="#d5d9de", ec="#222222", lw=0.9))
    sk = loc.intersect(cq.Face.makePlane(200, 200, basePnt=cq.Vector(0, 0, 2.0), dir=cq.Vector(0, 0, 1)))
    for e in sk.Edges():
        pts = np.array([e.positionAt(t).toTuple() for t in np.linspace(0, 1, 80)])
        bx.plot(pts[:, 0], pts[:, 1], color="#222222", lw=0.8)
    s = f["limit_slot"]
    dim_lin(bx, (0, 0), tuple(g.polar(get(s, "r_in"), 200).toTuple()[:2]), 0, "R22 0/-0.02", _c(s, "r_in"), ext=False)
    leader(bx, tuple(g.polar(get(s, "r_out"), 150).toTuple()[:2]), (-50, 34), "限位弧槽外 R27.75 +0.02/0\n端部 R2.88", _c(s, "r_out"))
    for p in (get(s, "phi_start"), get(s, "phi_start") + get(s, "span")):
        a = g.polar(30.5, p)
        bx.plot([0, a.x], [0, a.y], color=COL["mesh"], lw=0.5, ls="--")
        bx.text(a.x * 1.08, a.y * 1.08, f"{p % 360:.2f}°", color=COL["mesh"], fontsize=7, ha="center")
    bx.text(0, -46, "槽深 4、端圓心 88.05°→331.89°（逆時針 243.84°）：網格量得\n推算 J6 機械行程約 ±123°：待確認", color=COL["pending"], fontsize=7.5, ha="center")
    bx.set_xlim(-50, 50)
    bx.set_ylim(-50, 48)
    bx.set_title("z = 2 切面（限位槽；與左圖同為從工具側看）", fontsize=9)

    # 剖面 A-A（y = 0）
    cx = fig.add_axes([0.66, 0.25, 0.34, 0.55])
    cx.set_aspect("equal")
    cx.axis("off")
    draw_section(cx, loc, "#b7bcc4")
    H, web, dep = get(f, "height"), get(f, "web_thickness"), get(f, "bore_depth")
    dim_lin(cx, (R, 0), (R, H), -4, "10.5 0/-0.02", _c(f, "height"))
    dim_lin(cx, (R, 0), (R, web), -10, "3.5 +0.02/0", _c(f, "web_thickness"))
    dim_lin(cx, (0, web), (0, H), 0, "7 +0.02/0", _c(f, "bore_depth"), ext=False)
    dim_lin(cx, (-R, H), (R, H), 5, "Ø57", _c(f, "outer_d"))
    dim_lin(cx, (-get(f, "flat_dist"), H), (20, H), 10, "D 面 18 至 R20", _c(f, "flat_dist"))
    dim_lin(cx, (22, 0), (28.5, 0), -5, "槽 4 深（網格）", COL["mesh"], ext=False)
    cx.set_xlim(-40, 48)
    cx.set_ylim(-20, 26)
    cx.set_title("剖面 A-A（y = 0，含 D 面）", fontsize=9)
    legend(cx, -38, -8, dy=2.4)
    fig.savefig(path.with_suffix(".png"))
    fig.savefig(path.with_suffix(".svg"))
    plt.close(fig)


# ---------------------------------------------------------------- 圖 3：探針支架兩版剖面


def draw_tool_sections(ip: dict, tp: dict, builds: dict, path: Path) -> None:
    plt = _setup()
    fig = plt.figure(figsize=(16.5, 10.5), dpi=150)
    title_block(fig, "PiPER X 探針支架 v0.1 — y = 0 剖面（示意圖，非加工圖、勿據以加工）",
                "座標 = link6（z = 0 為 J6 輸出端安裝面）；單位 mm。探針與插座為佔位幾何（型號待確認）；綠色 = 本設計參數，可在 params/probe_tool_v01.yaml 修改。")
    fills = {"reference": "#e3e6ea", "purchased": "#b7bcc4", "custom": "#9fc3ea", "placeholder": "#f2a6a6"}
    for k, (variant, tb) in enumerate(builds.items()):
        ax = fig.add_axes([0.02 + k * 0.49, 0.03, 0.47, 0.88])
        ax.set_aspect("equal")
        ax.axis("off")
        for n, p in tb.parts.items():
            fc = fills.get(p.kind, "#cccccc")
            if n == "PX_tip_insert":
                fc = "#f1d27a"
            if n == "PX_probe_tube":
                fc = "#d9d9de"
            draw_section(ax, p.shape, fc)
        L = tb.layout
        green, red = COL["design"], COL["pending"]
        xr = 30
        levels = [(0.0, "0  J6 安裝面"), (L["tube_rear_z"], f"{L['tube_rear_z']:.1f}  探針桿後端"), (L["boss_top_z"], f"{L['boss_top_z']:.1f}  軸套頂"),
                  (L["tube_front_z"], f"{L['tube_front_z']:.1f}  探針桿前端"), (L["nose_end_z"], f"{L['nose_end_z']:.1f}  針座前端"), (L["tip_z"], f"{L['tip_z']:.1f}  TCP 針尖（未壓縮）")]
        if variant == "flange":
            levels[1:1] = [(L["spigot_bottom_z"], f"{L['spigot_bottom_z']:.1f}  止口底"), (L["shoulder_bottom_z"], f"{L['shoulder_bottom_z']:.1f}  法蘭頂 / 肩面"), (L["shoulder_top_z"], f"{L['shoulder_top_z']:.1f}  肩頂 / 軸套底")]
        else:
            levels[1:1] = [(L["plate_top_z"], f"{L['plate_top_z']:.1f}  底板頂 / 軸套底")]
        for z, txt in levels:
            ax.plot([12, xr], [z, z], color="#888888", lw=0.4, ls=":")
            col = red if "TCP" in txt else green
            ax.text(xr + 0.8, z, txt, fontsize=7.5, va="center", color=col)
        ax.plot([0], [L["tip_z"]], marker="x", color=red, ms=8)
        # 直徑與長度
        dim_lin(ax, (-6, L["tube_rear_z"] + 25), (6, L["tube_rear_z"] + 25), 0, "Ø12/Ø8 探針桿", green, ext=False)
        dim_lin(ax, (-10, L["boss_top_z"]), (10, L["boss_top_z"]), 3.0, "Ø20 軸套", green)
        dim_lin(ax, (-16, L["tube_rear_z"]), (-16, L["tube_front_z"]), 0, f"探針桿長 {L['tube_len']:.1f}", green, ext=False)
        leader(ax, (4.5, (L["tube_front_z"] + L["nose_end_z"]) / 2), (14, (L["tube_front_z"] + L["nose_end_z"]) / 2 + 3), "錐頭 Ø12→Ø4 長 12", green)
        leader(ax, (0.6, (L["nose_end_z"] + L["tip_z"]) / 2), (14, L["tip_z"] - 1.5), "探針伸出 8（待確認）", red)
        leader(ax, (0, L["receptacle_rear_z"] + 3), (-38, L["receptacle_rear_z"] + 3), "探針插座壓入孔 Ø1.7（待確認）", red, ha="left")
        leader(ax, (6, L["tube_front_z"] - 4), (16, L["tube_front_z"] - 14), "M2 止付螺絲固定針座", green)
        leader(ax, (-10, L["set_screw_z"]), (-38, L["set_screw_z"] + 8), "2×M3 止付螺絲夾探針桿（90°/270°）", green, ha="left")
        leader(ax, (6, L["cable_pocket_z0"] + 3), (12, (L["tube_seat_z"] + L["boss_top_z"]) / 2), "Ø6 電纜袋\n+ 4 mm 側槽出線", green)
        if variant == "flange":
            a = tp["adapter_flange"]
            dim_lin(ax, (-25, L["shoulder_top_z"]), (25, L["shoulder_top_z"]), 4.0, "Ø50 肩", green)
            dim_lin(ax, (-get(a, "spigot_d") / 2, L["spigot_bottom_z"]), (get(a, "spigot_d") / 2, L["spigot_bottom_z"]), -6.0, "止口 Ø39.98（法蘭 Ø40 +0.02/+0.04）", green)
            leader(ax, (-28.5, 7.0), (-42, -6), "官方法蘭 + 4×M3×14 沉頭徑向（z=7）\n吃入底座 5.5 mm", COL["manual"], ha="left")
            ax.set_title("flange 版：經官方法蘭（建議）", fontsize=11)
        else:
            a = tp["adapter_direct"]
            dim_lin(ax, (-18, 0), (18, 0), -6.0, "底板 Ø36（輸出端 Ø38）", green)
            leader(ax, (13.5, 5.2), (22, -8), "6×M3×8 內六角，沉孔 Ø6，吃入 4.5（J6 深 5）", green)
            leader(ax, (-12.1, -1.0), (-42, -8), "2×Ø4 定位銷（第二支菱形）\nJ6 銷孔公差待確認", red, ha="left")
            ax.set_title("direct 版：直鎖 J6 輸出端（無 J6 機械限位）", fontsize=11)
        ax.set_xlim(-45, 75)
        ax.set_ylim(-14, L["tip_z"] + 6)
        if k == 0:
            legend(ax, -44, 70, dy=4.0)
    fig.savefig(path.with_suffix(".png"))
    fig.savefig(path.with_suffix(".svg"))
    plt.close(fig)
