"""離線可達性分析命令列（不需要 MoveIt；有 ROS 時也可 ros2 run pcb_probe probe_reach）。

  python3 -m pcb_probe.reach_cli --robot piper_x --tool probe_v1_assumed --scene pcb_kicad_demo \\
      --task multi_pad --report log/reach/demo.json        # 另輸出同名 .svg（綠 = 可達、紅 = 不可達）

只檢查運動學（IK、關節裕度、可操作度）；碰撞與路徑由 MoveIt dry-run（probe_sequence --mode dry_run）驗證。
exit code：0 全部可達；2 有不可達焊盤；1 設定錯誤。
"""

import argparse
import json
import os
import sys

from .config import ConfigError, load_robot, load_scene, load_task, load_tool
from .reach import analyze, find_description_urdf


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default=os.environ.get("PROBE_ROBOT", "piper_x"))
    ap.add_argument("--tool", default="probe_v1_assumed")
    ap.add_argument("--scene", default="pcb_kicad_demo")
    ap.add_argument("--variant", default="nominal")
    ap.add_argument("--task", default="multi_pad")
    ap.add_argument("--urdf", default="", help="URDF 檔（預設依機型設定 description 尋找官方 URDF）")
    ap.add_argument("--report", default="")
    args = ap.parse_args(argv)
    try:
        profile = load_robot(args.robot)
        tool = load_tool(args.tool)
        scene = load_scene(args.scene, args.variant)
        task = load_task(args.task)
        urdf = args.urdf or find_description_urdf(profile)
    except (ConfigError, FileNotFoundError) as exc:
        print(f"[reach] 錯誤：{exc}", file=sys.stderr)
        return 1
    with open(urdf, encoding="utf-8") as f:
        rows = analyze(scene, tool, profile, task, f.read())
    ok = [r for r in rows if r["reachable"]]
    print(f"[reach] {profile.name} + {tool.name}（法蘭→針尖 {tool.tip_distance * 1e3:.0f} mm）@ {scene.name}/{scene.variant}："
          f"{len(ok)}/{len(rows)} 個焊盤運動學可達（未含碰撞）")
    print(f"{'point':<10}{'reach':>6}{'yaw':>6}{'margin':>8}{'σmin':>8}{'dist_m':>8}")
    for r in rows:
        b = r["best"] or {}
        print(f"{r['point']:<10}{'yes' if r['reachable'] else 'NO':>6}{b.get('yaw_deg', float('nan')):>6.0f}"
              f"{b.get('joint_margin_rad', float('nan')):>8.3f}{b.get('min_singular_value', float('nan')):>8.4f}"
              f"{r['distance_from_base_m']:>8.3f}")
    if args.report:
        os.makedirs(os.path.dirname(os.path.abspath(args.report)), exist_ok=True)
        rep = {"robot": profile.name, "tool": tool.name, "tool_tip_distance_m": tool.tip_distance,
               "scene": scene.name, "variant": scene.variant, "urdf": urdf, "collision_checked": False,
               "reachable": len(ok), "total": len(rows), "points": rows}
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump(rep, f, ensure_ascii=False, indent=2)
        if scene.kicad.get("file"):
            from .kicad_pcb import load_board
            from .kicad_viz import board_svg
            b = load_board(scene.kicad["file"])
            sel = [b.pad(n) for n in scene.kicad.get("selected", [])]
            st = {r["point"]: "reachable" if r["reachable"] else "unreachable" for r in rows}
            with open(os.path.splitext(args.report)[0] + ".svg", "w", encoding="utf-8") as f:
                f.write(board_svg(b, selected=sel, states=st, title=f"reach: {tool.name} @ {scene.name}"))
        print(f"[reach] → {args.report}")
    return 0 if len(ok) == len(rows) else 2


if __name__ == "__main__":
    sys.exit(main())
