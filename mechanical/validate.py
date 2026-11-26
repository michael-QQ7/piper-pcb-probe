"""驗證 PiPER X 探針末端執行器 v0.1（需先執行 build.py）。

檢查：介面參數 vs 官方網格 / 手冊相對角、官方法蘭模型 vs flange.stl、實體有效、干涉、孔位同軸、
止口 / 直鎖配合、TCP、繞 J6 全行程與殼體間隙、第二階段碰撞模型包絡、質量、STEP 重讀。
報告：log/mechanical/validate_<時間>.json；任何 FAIL → exit 1（WARN / INFO 不影響）。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import yaml  # noqa: E402

from piper_ee import checks, interface, params, probe_tool  # noqa: E402

EXPORT = params.MECH_DIR / "export"
LOG = params.REPO_DIR / "log" / "mechanical"
PHASE2_TOOL = params.REPO_DIR / "src" / "pcb_probe" / "config" / "tools" / "probe_demo.yaml"


def variant_checks(ip: dict, tp: dict, variant: str) -> list[dict]:
    tb = probe_tool.build(ip, tp, variant)
    P = tb.parts
    rot = [n for n, p in P.items() if p.kind != "reference"]
    res = [checks.check_validity(P), checks.check_interference(P)]
    out_m3 = ip["j6_output"]["m3_taps"]
    r_tap = params.get(out_m3, "drill_d") / 2.0
    if variant == "flange":
        f = ip["flange"]
        r34 = params.get(f, "csk_holes.d") / 2.0
        res.append(checks.check_coaxial("H1", "法蘭 6 沉頭孔 ↔ J6 輸出端 M3", P["AgileX_flange_ref"].shape, r34, P["J6_output_ref"].shape, r_tap, 6))
        res.append(
            checks.check_coaxial(
                "H2", "底座 4 徑向 M3 底孔 ↔ 法蘭徑向孔",
                P["PX_adapter_flange"].shape, params.get(tp, "adapter_flange.radial_tap_drill_d") / 2.0,
                P["AgileX_flange_ref"].shape, params.get(f, "radial_holes.d") / 2.0, 4,
                axis="radial", zrange=(0.0, params.get(f, "height")),
            )
        )
        res.extend(checks.check_flange_fit(ip, tp, tb))
    else:
        a = tp["adapter_direct"]
        res.append(checks.check_coaxial("H1", "底座 6 穿孔 ↔ J6 輸出端 M3", P["PX_adapter_direct"].shape, params.get(a, "screw_clear_d") / 2.0, P["J6_output_ref"].shape, r_tap, 6))
        pin_r = params.get(ip, "j6_output.pin_holes.d") / 2.0
        res.append(checks.check_coaxial("H2", "定位銷 ↔ J6 輸出端 Ø4 銷孔", P["dowel_pin_round"].shape.fuse(P["dowel_pin_diamond"].shape), pin_r, P["J6_output_ref"].shape, pin_r, 2))
        res.extend(checks.check_direct_fit(ip, tp))
    res.append(checks.check_tcp(tb, tp))
    res.append(checks.check_housing_clearance(tb, rot))
    res.append(checks.check_phase2_envelope(tb, rot, yaml.safe_load(PHASE2_TOOL.read_text(encoding="utf-8"))))
    res.append(checks.check_mass(tb))
    # 匯出檔重讀：與這次重建的幾何比對（也能抓出 export/ 過期）
    out = EXPORT / variant
    files = {n: out / "parts" / f"{n}.step" for n in rot}
    missing = [str(p) for p in files.values() if not p.exists()]
    if missing:
        res.append(checks.result("S1", "STEP 匯出後重讀", False, f"缺檔，請先執行 build.py：{missing[:2]}…"))
    else:
        res.append(checks.check_step_roundtrip(files, P))
        asm_path = out / f"piperx_probe_v01_{variant}_asm.step"
        res.append(checks.check_assembly_step(asm_path, len(P), sum(p.volume_mm3 for p in P.values())))
    for r in res:
        r["variant"] = variant
    return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", type=Path, default=None)
    a = ap.parse_args()
    t0 = time.time()
    ip, tp = params.interface(), params.tool()
    res: list[dict] = []
    res.append(checks.check_manual_relations(ip))
    res.extend(checks.check_interface_vs_mesh(ip))
    res.append(checks.check_flange_vs_mesh(ip, interface.flange_ref_local(ip)))
    res.append(checks.check_gripper_vs_flange(ip))
    res.extend(checks.check_frames(ip))
    res.extend(checks.check_engagement(ip, tp))
    for r in res:
        r["variant"] = "interface"
    for v in probe_tool.VARIANTS:
        res.extend(variant_checks(ip, tp, v))

    status_rows = params.collect_status(ip) + params.collect_status(tp)
    counts: dict[str, int] = {}
    for _, _, st, _ in status_rows:
        counts[st] = counts.get(st, 0) + 1
    pending = [{"param": p, "value": v} for p, v, st, _ in status_rows if st == "pending"]

    n_fail = sum(r["status"] == "FAIL" for r in res)
    summary = {
        "time": datetime.now().isoformat(timespec="seconds"),
        "duration_s": round(time.time() - t0, 1),
        "result": "PASS" if n_fail == 0 else "FAIL",
        "counts": {s: sum(r["status"] == s for r in res) for s in ("PASS", "FAIL", "WARN", "INFO")},
        "param_status_counts": counts,
        "pending_params": pending,
        "checks": res,
    }
    report = a.report or LOG / f"validate_{datetime.now():%Y%m%d-%H%M%S}.json"
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=float), encoding="utf-8")

    sys.stdout.reconfigure(encoding="utf-8")
    for r in res:
        print(f"[{r['status']:4s}] {r['variant']:9s} {r['id']:3s} {r['name']}：{r['detail']}")
    print(f"\n結果 {summary['result']}：{summary['counts']}，{summary['duration_s']} s；參數狀態 {counts}；待確認 {len(pending)} 項")
    print(f"報告：{report}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
