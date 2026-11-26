"""多焊盤探測序列節點：ros2 run pcb_probe probe_sequence [選項]

  --sequence kicad_demo        config/sequence/<name>.yaml（場景 / 工具 / 任務 / 量測 / 順序 / 執行模式）
  --mode dry_run|sim|hardware  覆寫執行模式（預設取序列設定，出廠為 dry_run；hardware 本階段一律拒絕）
  --robot piper_x              機型（預設 PROBE_ROBOT 或序列設定）
  --points TP1.1 R1.2 …        只處理指定焊盤（預設：場景 KiCad 篩選結果全部）
  --max-points N               最多處理 N 個（依排序後順序）
  --report PATH                JSON 報告；同名 .csv（量測表）與 .svg（板子 + 探測順序）一併輸出
exit code：0 完成；1 系統 / 設定錯誤；2 規劃拒絕而中止（on_refuse: abort）；3 執行失敗 / 未確認接觸；4 安全聯鎖拒絕
"""

import argparse
import csv
import json
import os
import sys
import time

import rclpy

from .config import (ConfigError, load_measurement_cfg, load_robot, load_scene, load_sequence, load_task,
                     load_tool)
from .measurement import make_measurement
from .moveit_io import MoveItIO
from .sequence import SequenceRunner, frame_chain_report
from .task import Outcome, ProbeTask, exit_code


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sequence", default="kicad_demo")
    ap.add_argument("--mode", choices=["dry_run", "sim", "hardware"], default=None)
    ap.add_argument("--robot", default=None)
    ap.add_argument("--variant", default=None)
    ap.add_argument("--points", nargs="*", default=None)
    ap.add_argument("--max-points", type=int, default=None)
    ap.add_argument("--report", default="")
    ap.add_argument("--wait", type=float, default=60.0)
    return ap


def write_outputs(report, scene, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2, default=float)
    stem = os.path.splitext(path)[0]
    rows = []
    for e in report.get("entries", []):
        m = e.get("measurement") or {}
        rows.append({"index": e["index"], "point": e["point"], "net": e.get("net"), "state": e["state"],
                     "plan_code": e["plan"]["code"], "value": m.get("value"), "unit": m.get("unit"),
                     "verdict": m.get("verdict"), "simulated": m.get("simulated"),
                     "compression_mm": round((e.get("contact") or {}).get("compression_m", 0) * 1e3, 4)
                     if e.get("contact") else None,
                     "base_x_m": e["base_xyz_m"][0], "base_y_m": e["base_xyz_m"][1], "base_z_m": e["base_xyz_m"][2]})
    if rows:
        with open(stem + ".csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    if scene.kicad.get("file"):
        from .kicad_pcb import load_board
        from .kicad_viz import board_svg
        b = load_board(scene.kicad["file"])
        sel = [b.pad(n) for n in scene.kicad.get("selected", [])]
        with open(stem + ".svg", "w", encoding="utf-8") as f:
            f.write(board_svg(b, selected=sel, order=report.get("order", {}).get("points"),
                              states={e["point"]: e["state"] for e in report.get("entries", [])},
                              title=f"{os.path.basename(scene.kicad['file'])} — {report.get('mode')}: "
                                    f"green=pass, purple=refused, blue=planned"))


def run(args, log=print):
    report = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "virtual_only": True, "args": vars(args)}
    try:
        seq = load_sequence(args.sequence)
        robot = args.robot or os.environ.get("PROBE_ROBOT") or seq.get("robot") or "piper_x"
        profile = load_robot(robot)
        tool = load_tool(seq.get("tool") or profile.default_tool)
        scene = load_scene(seq["scene"], args.variant or seq.get("variant", "nominal"))
        task_cfg = load_task(seq["task"])
        mcfg = load_measurement_cfg(seq["measurement"])
        if args.max_points is not None:
            seq["execution"]["max_points"] = args.max_points
        meas = make_measurement({k: v for k, v in mcfg.items() if not k.startswith("_")})
    except (ConfigError, ValueError) as exc:
        out = Outcome("CONFIG_INVALID", str(exc))
        report["result"] = out.as_dict()
        return report, None, exit_code(out.code)
    mode = args.mode or seq["execution"]["mode"]
    report["config"] = {"sequence": seq["_path"], "robot": profile.path, "tool": tool.path, "scene": scene.path,
                        "variant": scene.variant, "task": task_cfg["_path"], "measurement": mcfg["_path"],
                        "kicad": {k: v for k, v in scene.kicad.items() if k != "excluded"},
                        "kicad_excluded": scene.kicad.get("excluded", []),
                        "tool_assumptions": tool.assumptions}
    io = MoveItIO(profile, "pcb_probe_sequence")
    try:
        task = ProbeTask(io, profile, tool, scene, task_cfg, log=log)
        prep = task.prepare(apply_scene=True, ready_timeout=args.wait)
        report["prepare"] = prep.as_dict()
        if not prep.ok:
            log(f"[refuse] {prep.code}: {prep.message}")
            report["result"] = prep.as_dict()
            return report, scene, exit_code(prep.code)
        report["frames"] = frame_chain_report(task)
        q0 = io.current_joints()
        runner = SequenceRunner(io, task, seq, meas, mode=mode, log=log, points=args.points)
        try:
            report.update(runner.run())
        except KeyError as exc:
            out = Outcome("CONFIG_INVALID", str(exc))
            report["result"] = out.as_dict()
            return report, scene, exit_code(out.code)
        q1 = io.current_joints()
        report["motion"] = {"trajectories_sent": io.exec_count,
                            "joint_change_rad": max(abs(a - b) for a, b in zip(q0, q1))}
        io.spin_for(0.3)
        code = report["result"]["code"]
        return report, scene, exit_code(code)
    finally:
        io.destroy_node()


def main(argv=None):
    args = build_parser().parse_args(argv)
    rclpy.init()
    t0 = time.monotonic()
    try:
        report, scene, rc = run(args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    report["duration_s"] = round(time.monotonic() - t0, 2)
    if args.report:
        if scene is not None:
            write_outputs(report, scene, args.report)
        else:
            os.makedirs(os.path.dirname(os.path.abspath(args.report)), exist_ok=True)
            with open(args.report, "w", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2, default=float)
        print(f"[report] {args.report}")
    res = report.get("result", {})
    s = report.get("summary")
    if s:
        print(f"[summary] {json.dumps(s, ensure_ascii=False)}")
    print(f"==== {res.get('code')}：{res.get('message')} ====")
    sys.exit(rc)


if __name__ == "__main__":
    main()
