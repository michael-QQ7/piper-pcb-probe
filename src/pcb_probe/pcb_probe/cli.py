"""命令列入口：ros2 run pcb_probe probe_task [選項]

  --robot piper_x [--tool probe_demo] --scene pcb_demo --variant nominal --point TP1
  --plan-only        只規劃與驗證，不執行
  --dwell S          停在測點上方 S 秒（預設取任務設定 approach.dwell_s）
  --no-apply-scene   不重新套用場景（只檢查場景是否齊全）
  --report PATH      輸出 JSON 報告
exit code：0 成功；2 規劃階段拒絕（不可達 / 碰撞 / 路徑不完整）；3 執行失敗；1 系統或設定錯誤
"""

import argparse
import json
import os
import sys
import time

import rclpy

from .config import ConfigError, load_robot, load_scene, load_task, load_tool
from .moveit_io import MoveItIO
from .task import CODES, Outcome, ProbeTask, exit_code


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default=os.environ.get("PROBE_ROBOT", "piper_x"))
    ap.add_argument("--tool", default=None, help="預設取機型設定的 default_tool")
    ap.add_argument("--scene", default="pcb_demo")
    ap.add_argument("--variant", default="nominal")
    ap.add_argument("--task", default="single_point")
    ap.add_argument("--point", default="TP1")
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--dwell", type=float, default=None, help="覆寫停在測點上方的秒數（approach.dwell_s）")
    ap.add_argument("--no-apply-scene", action="store_true")
    ap.add_argument("--report", default="")
    ap.add_argument("--wait", type=float, default=60.0, help="等待 MoveIt / 控制器就緒秒數")
    return ap


def run(args, node_name="pcb_probe_task", log=print):
    """執行一次單測點任務，回傳 (report dict, exit code)。呼叫前需 rclpy.init()。"""
    report = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "virtual_only": True,
              "args": vars(args)}
    t0 = time.monotonic()
    try:
        profile = load_robot(args.robot)
        tool = load_tool(args.tool or profile.default_tool)
        scene = load_scene(args.scene, args.variant)
        task_cfg = load_task(args.task)
        if args.dwell is not None:
            task_cfg["approach"]["dwell_s"] = max(0.0, float(args.dwell))
    except ConfigError as exc:
        out = Outcome("CONFIG_INVALID", str(exc))
        report["result"] = out.as_dict()
        return report, exit_code(out.code)
    report["config"] = {"robot": profile.path, "tool": tool.path, "scene": scene.path, "task": task_cfg["_path"],
                        "variant": scene.variant, "variant_description": scene.variant_description}
    io = MoveItIO(profile, node_name)
    try:
        task = ProbeTask(io, profile, tool, scene, task_cfg, log=log)
        prep = task.prepare(apply_scene=not args.no_apply_scene, ready_timeout=args.wait)
        report["prepare"] = prep.as_dict()
        if not prep.ok:
            log(f"[refuse] {prep.code}: {prep.message}")
            report["result"] = prep.as_dict()
            return report, exit_code(prep.code)
        task.publish_markers(args.point, None, f"PLAN {args.point} ...")
        q0 = io.current_joints()
        outcome, plan = task.plan_point(args.point)
        report["plan"] = outcome.as_dict()
        if not outcome.ok:
            task.publish_markers(args.point, None, f"REFUSED {args.point}: {outcome.code}")
            log(f"[refuse] {outcome.code}（{CODES.get(outcome.code, '')}）：{outcome.message}")
            log("[refuse] 未送出任何軌跡（拒絕執行）")
            report["result"] = outcome.as_dict()
        else:
            task.publish_markers(args.point, plan.targets, f"PLAN OK {args.point}")
            log(f"[plan] {outcome.message}")
            if args.plan_only:
                report["result"] = outcome.as_dict()
            else:
                ex = task.execute(plan)
                report["execute"] = ex.as_dict()
                report["result"] = ex.as_dict()
                log(f"[{'done' if ex.ok else 'fail'}] {ex.message}")
        q1 = io.current_joints()
        report["motion"] = {"trajectories_sent": io.exec_count,
                            "joint_change_rad": max(abs(a - b) for a, b in zip(q0, q1))}
        io.spin_for(0.3)  # 讓最後的標記送出
        return report, exit_code(report["result"]["code"])
    finally:
        report["duration_s"] = round(time.monotonic() - t0, 2)
        io.destroy_node()


def main(argv=None):
    args = build_parser().parse_args(argv)
    rclpy.init()
    try:
        report, rc = run(args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    if args.report:
        os.makedirs(os.path.dirname(os.path.abspath(args.report)), exist_ok=True)
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2, default=float)
        print(f"[report] {args.report}")
    res = report.get("result", {})
    print(f"==== {res.get('code')}：{res.get('message')} ====")
    sys.exit(rc)


if __name__ == "__main__":
    main()
