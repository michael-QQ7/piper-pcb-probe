"""建置 PiPER X 探針末端執行器 v0.1：產生 STEP / STL / BOM / 候選碰撞模型 / 預覽圖到 mechanical/export/。

用法（專案根目錄）：
  Windows : mechanical\\.venv\\Scripts\\python.exe mechanical\\build.py
  macOS   : mechanical/.venv/bin/python mechanical/build.py
選項：--variant flange|direct|all（預設 all）、--no-preview
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from piper_ee import assembly as asm  # noqa: E402
from piper_ee import checks, drawings, interface, params, probe_tool  # noqa: E402

EXPORT = params.MECH_DIR / "export"


def rotating_parts(tb) -> list[str]:
    return [n for n, p in tb.parts.items() if p.kind != "reference"]


def build_variant(ip: dict, tp: dict, variant: str, preview: bool) -> dict:
    t0 = time.time()
    tb = probe_tool.build(ip, tp, variant)
    out = EXPORT / variant
    files = asm.export_parts(tb, out)
    asm.export_assembly(tb, out / f"piperx_probe_v01_{variant}_asm.step")
    asm.write_bom(tb, out / "bom.csv", asm.hardware(variant))
    segs = checks.collision_segments(tb, rotating_parts(tb), margin=params.get(tp, "collision_margin"))
    tip = [0.0, 0.0, round(tb.layout["tip_z"] / 1000.0, 6), 0.0, 0.0, 0.0]
    asm.write_tool_yaml(
        out / f"probe_piperx_v01_{variant}.tool.yaml",
        f"probe_piperx_v01_{variant}",
        f"PiPER X 探針末端執行器 v0.1（{variant} 版）",
        tip,
        segs,
    )
    (out / "layout.json").write_text(
        json.dumps({"variant": variant, "units": "mm, link6 frame", "layout": tb.layout, "tip_xyz_rpy_m": tip}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    if preview:
        title = "PiPER X 探針末端執行器 v0.1 — " + ("經官方法蘭" if variant == "flange" else "直鎖 J6 輸出端")
        asm.render_preview(tb, out / f"preview_{variant}.png", title, tb.layout)
    print(f"[{variant}] {len(files)} 個零件 STEP、組合件、BOM、碰撞模型 {len(segs)} 段，{time.time() - t0:.1f}s → {out}")
    return {"variant": variant, "files": {k: str(v) for k, v in files.items()}, "segments": segs, "tb": tb}


def build_reference(ip: dict) -> None:
    ref = EXPORT / "reference"
    asm.save_step(
        [
            ("J6_output_ref", interface.j6_output_ref(ip), probe_tool.COLORS["reference"]),
            ("J6_housing_ref", interface.j6_housing_ref(ip), probe_tool.COLORS["reference"]),
        ],
        ref / "piperx_j6_interface_ref.step",
        "piperx_j6_interface_ref",
    )
    asm.save_step([("AgileX_flange_ref", interface.flange_ref_local(ip), probe_tool.COLORS["flange"])], ref / "agilex_flange_ref_local.step", "AgileX_flange_ref")
    print(f"[reference] J6 介面參考件、官方法蘭（法蘭自身座標）→ {ref}")


def export_official_meshes(ip: dict) -> None:
    """把官方網格轉到 link6 座標輸出 STL（只給 SolidWorks 當外形參考；git 忽略，需要時重跑 build.py 產生）。"""
    import numpy as np
    import trimesh

    out = EXPORT / "reference" / "official_mesh_link6"
    out.mkdir(parents=True, exist_ok=True)
    U = params.URDF_DIR
    T5 = trimesh.transformations.euler_matrix(np.pi / 2, 0, 0, "sxyz")
    T5[:3, 3] = [0, -0.035, 0]  # piper_x_description.urdf joint6 origin
    Rz = trimesh.transformations.rotation_matrix(np.radians(params.get(ip, "flange.install_rotation")), [0, 0, 1])
    seat = np.eye(4)
    seat[2, 3] = params.get(ip, "gripper.spigot_bottom_z") / 1000.0
    items = {
        "link5_piper_x.stl": (U / "piper_x/meshes/link5.stl", np.linalg.inv(T5)),
        "link6_piper_x.stl": (U / "piper_x/meshes/link6.stl", np.eye(4)),
        "flange_agilex.stl": (U / "piper_x/meshes/flange.stl", Rz),
        "gripper_base_agilex.stl": (U / "agx_gripper/meshes/gripper_base.stl", Rz @ seat),
    }
    for name, (src, T) in items.items():
        m = trimesh.load(str(src), force="mesh")
        m.apply_transform(T)
        m.apply_scale(1000.0)  # STEP / SolidWorks 用 mm
        m.export(str(out / name))
    print(f"[reference] 官方網格（link6 座標、mm）→ {out}（git 忽略）")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="all", choices=["all", *probe_tool.VARIANTS])
    ap.add_argument("--no-preview", action="store_true")
    a = ap.parse_args()
    ip, tp = params.interface(), params.tool()
    build_reference(ip)
    export_official_meshes(ip)
    variants = probe_tool.VARIANTS if a.variant == "all" else (a.variant,)
    builds = {v: build_variant(ip, tp, v, preview=not a.no_preview)["tb"] for v in variants}
    if not a.no_preview:
        dwg = EXPORT / "drawings"
        drawings.draw_j6_interface(ip, dwg / "01_j6_interface")
        drawings.draw_flange(ip, dwg / "02_agilex_flange")
        if len(builds) == len(probe_tool.VARIANTS):
            drawings.draw_tool_sections(ip, tp, builds, dwg / "03_probe_tool_sections")
        print(f"[drawings] 尺寸示意圖（PNG + SVG）→ {dwg}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
