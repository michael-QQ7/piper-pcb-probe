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
from piper_ee import checks, interface, params, probe_tool  # noqa: E402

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
    return {"variant": variant, "files": {k: str(v) for k, v in files.items()}, "segments": segs}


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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="all", choices=["all", *probe_tool.VARIANTS])
    ap.add_argument("--no-preview", action="store_true")
    a = ap.parse_args()
    ip, tp = params.interface(), params.tool()
    build_reference(ip)
    variants = probe_tool.VARIANTS if a.variant == "all" else (a.variant,)
    for v in variants:
        build_variant(ip, tp, v, preview=not a.no_preview)
    return 0


if __name__ == "__main__":
    sys.exit(main())
