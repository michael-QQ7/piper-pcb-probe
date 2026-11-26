"""匯出：STEP（組合件 + 單件）、STL、BOM、候選碰撞模型、預覽圖。"""

from __future__ import annotations

import csv
import re
from pathlib import Path

import cadquery as cq
import numpy as np
import yaml

from .params import get

STEP_TIME_RE = re.compile(r"(FILE_NAME\('[^']*',')[^']*(')")
FIXED_STAMP = "2026-01-01T00:00:00"


def _normalize_step(path: Path) -> None:
    """固定 STEP 標頭時間戳，讓相同幾何重建時檔案位元組不變（方便 git 比對）。"""
    txt = path.read_text(encoding="latin-1")
    path.write_text(STEP_TIME_RE.sub(rf"\g<1>{FIXED_STAMP}\g<2>", txt, count=1), encoding="latin-1")


def save_step(items: list[tuple[str, cq.Shape, tuple]], path: Path, name: str) -> Path:
    names = {n for n, _, _ in items}
    assy = cq.Assembly(name=name if name not in names else f"{name}_asm")
    for n, shape, color in items:
        assy.add(shape, name=n, color=cq.Color(*color))
    path.parent.mkdir(parents=True, exist_ok=True)
    assy.export(str(path), exportType="STEP")
    _normalize_step(path)
    return path


def export_parts(tb, outdir: Path, stl: bool = True) -> dict[str, Path]:
    files: dict[str, Path] = {}
    for n, p in tb.parts.items():
        if p.kind == "reference":
            continue
        files[n] = save_step([(n, p.shape, p.color)], outdir / "parts" / f"{n}.step", n)
        if stl and p.kind == "custom":
            (outdir / "stl").mkdir(parents=True, exist_ok=True)
            cq.exporters.export(p.shape, str(outdir / "stl" / f"{n}.stl"), tolerance=0.01, angularTolerance=0.1)
    return files


def export_assembly(tb, path: Path) -> Path:
    return save_step([(n, p.shape, p.color) for n, p in tb.parts.items()], path, path.stem)


def write_bom(tb, path: Path, extra: list[dict]) -> None:
    rows = []
    for n, p in tb.parts.items():
        if p.kind == "reference":
            continue
        rows.append({"item": n, "qty": 1, "kind": p.kind, "material": p.material, "mass_g": round(p.mass_g, 1), "note": p.note})
    rows.extend(extra)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8-sig") as f:  # utf-8-sig：Excel 直接開不亂碼
        w = csv.DictWriter(f, fieldnames=["item", "qty", "kind", "material", "mass_g", "note"])
        w.writeheader()
        w.writerows(rows)


def hardware(variant: str) -> list[dict]:
    if variant == "flange":
        return [
            {"item": "M3x8 內六角沉頭（法蘭→J6）", "qty": 6, "kind": "purchased", "material": "鋼", "mass_g": "", "note": "官方法蘭配件；手冊 MX17"},
            {"item": "M3x4 杯頭內六角（限位螺栓）", "qty": 1, "kind": "purchased", "material": "鋼", "mass_g": "", "note": "官方配件；PiPER X 安裝孔位待確認"},
            {"item": "M3x14 內六角沉頭（法蘭→底座，徑向）", "qty": 4, "kind": "purchased", "material": "鋼", "mass_g": "", "note": "與官方夾爪相同；吃入底座約 5.5 mm"},
            {"item": "M3x4 止付螺絲（夾探針桿）", "qty": 2, "kind": "purchased", "material": "鋼", "mass_g": "", "note": ""},
            {"item": "M2x3 止付螺絲（固定針座）", "qty": 1, "kind": "purchased", "material": "鋼", "mass_g": "", "note": ""},
            {"item": "彈簧探針 + 插座", "qty": 1, "kind": "purchased", "material": "", "mass_g": "", "note": "型號待確認（決定針座孔徑與 TCP）"},
        ]
    return [
        {"item": "M3x8 內六角圓柱頭 ISO 4762（底座→J6）", "qty": 6, "kind": "purchased", "material": "鋼", "mass_g": "", "note": "吃入 4.5 mm，J6 孔深 5"},
        {"item": "M3x4 止付螺絲（夾探針桿）", "qty": 2, "kind": "purchased", "material": "鋼", "mass_g": "", "note": ""},
        {"item": "M2x3 止付螺絲（固定針座）", "qty": 1, "kind": "purchased", "material": "鋼", "mass_g": "", "note": ""},
        {"item": "彈簧探針 + 插座", "qty": 1, "kind": "purchased", "material": "", "mass_g": "", "note": "型號待確認（決定針座孔徑與 TCP）"},
    ]


def write_tool_yaml(path: Path, name: str, desc: str, tip_xyz_rpy: list[float], segments: list[dict]) -> None:
    """輸出與 src/pcb_probe/config/tools/*.yaml 相同格式的候選工具檔（不自動安裝到第二階段設定）。"""
    data = {
        "name": name,
        "description": desc,
        "tip_xyz_rpy": tip_xyz_rpy,
        "segments": segments,
        "color": [0.85, 0.65, 0.13, 1.0],
    }
    header = (
        "# 由 mechanical/build.py 自動產生：PiPER X 探針末端執行器 v0.1 的候選碰撞模型（繞 J6 一圈的包絡 + 裕度）。\n"
        "# 座標相對法蘭座標系（link6），單位 m。尚未放進 src/pcb_probe/config/tools/，也未跑第二階段驗收。\n"
        "# ⚠ 探針型號待確認：tip_xyz_rpy 是佔位探針的自由長度針尖；換型號或實物標定後需更新。\n"
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(header + yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")


# ---------------------------------------------------------------- 預覽圖


def _tris(shape: cq.Shape, tol: float = 0.05):
    vs, ts = shape.tessellate(tol, 0.2)
    V = np.array([v.toTuple() for v in vs])
    return V[np.array(ts)] if ts else np.zeros((0, 3, 3))


def render_preview(tb, path: Path, title: str, layout: dict) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    plt.rcParams["font.sans-serif"] = ["Microsoft JhengHei", "Microsoft YaHei", "PingFang TC", "Noto Sans CJK TC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    light = np.array([0.4, -0.5, 0.75])
    light /= np.linalg.norm(light)
    cut = cq.Solid.makeBox(400, 400, 400, cq.Vector(-200, 0, -100))  # 保留 y ≤ 0 的一半做剖面

    fig = plt.figure(figsize=(14, 8), dpi=150)
    for k, (label, section) in enumerate([("外觀", False), ("y=0 剖面", True)]):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        polys, cols = [], []
        for p in tb.parts.values():
            shape = p.shape
            if section:
                try:
                    shape = shape.cut(cut)
                except Exception:
                    continue
                if shape.Volume() <= 1e-9:
                    continue
            T = _tris(shape)
            if len(T) == 0:
                continue
            n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1, keepdims=True)
            n = np.divide(n, nn, out=np.zeros_like(n), where=nn > 0)
            shade = 0.35 + 0.65 * np.abs(n @ light)
            base = np.array(p.color[:3])
            c = np.clip(base[None, :] * shade[:, None], 0, 1)
            alpha = p.color[3]
            polys.append(T)
            cols.append(np.c_[c, np.full(len(c), alpha)])
        P = np.vstack(polys)
        C = np.vstack(cols)
        ax.add_collection3d(Poly3DCollection(P, facecolors=C, edgecolors="none", linewidths=0))
        zmin, zmax = -10.0, layout["tip_z"] + 5.0
        half = 32.0
        ax.set_xlim(-half, half)
        ax.set_ylim(-half, half)
        ax.set_zlim(zmin, zmax)
        ax.set_box_aspect((2 * half, 2 * half, zmax - zmin))
        # 剖面保留 y ≤ 0 的一半，從 +y 側看切面
        ax.view_init(elev=18, azim=-60) if not section else ax.view_init(elev=8, azim=90)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_alpha(0.0)
        ax.set_xlabel("x [mm]")
        ax.set_ylabel("y [mm]")
        ax.set_zlabel("z [mm]（link6）")
        ax.set_title(label)
    fig.suptitle(title, fontsize=13)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def layout_table(tb, tp: dict) -> list[tuple[str, float]]:
    L = tb.layout
    rows = [
        ("J6 輸出端安裝面", 0.0),
        ("探針桿後端（座孔底）", L["tube_rear_z"]),
        ("軸套頂面", L["boss_top_z"]),
        ("探針桿前端", L["tube_front_z"]),
        ("針座前端", L["nose_end_z"]),
        ("針尖（TCP，未壓縮）", L["tip_z"]),
    ]
    if tb.variant == "flange":
        rows[1:1] = [("止口底面", L["spigot_bottom_z"]), ("法蘭頂面 / 肩面底", L["shoulder_bottom_z"]), ("肩面頂 / 軸套底", L["shoulder_top_z"])]
    else:
        rows[1:1] = [("底板頂面 / 軸套底", L["plate_top_z"])]
    _ = get(tp, "tcp_target_z")
    return rows
