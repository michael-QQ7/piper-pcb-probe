"""KiCad 焊盤擷取命令列（不需要 ROS；容器內也可用 `ros2 run pcb_probe kicad_pads`）。

  python3 -m pcb_probe.kicad_cli board.kicad_pcb --json pads.json --csv pads.csv --svg board.svg
  python3 -m pcb_probe.kicad_cli board.kicad_pcb --origin aux_axis --refs 'TP*' --side top --svg sel.svg

篩選（--refs / --nets / --exclude-nets / --side / --pad-types / --all）只影響輸出的焊盤清單與 SVG 標示；
不加任何篩選時輸出全部焊盤。座標為 pcb 座標系（mm，x 向右、y 向上，原點見 --origin）。
"""

import argparse
import json
import os
import sys

from .kicad_pcb import KicadParseError, PadFilter, load_board, select_pads, to_json_dict, write_csv
from .kicad_viz import board_svg


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", help=".kicad_pcb 檔")
    ap.add_argument("--origin", default="board_lower_left",
                    help="board_lower_left（預設）| aux_axis | grid | page | X,Y（KiCad 座標 mm）")
    ap.add_argument("--json", default="", help="輸出 JSON")
    ap.add_argument("--csv", default="", help="輸出 CSV（每列一個焊盤）")
    ap.add_argument("--svg", default="", help="輸出 SVG 視覺化")
    ap.add_argument("--refs", nargs="*", default=None, help="元件編號（萬用字元），例如 'TP*' R1")
    ap.add_argument("--nets", nargs="*", default=None)
    ap.add_argument("--exclude-nets", nargs="*", default=None)
    ap.add_argument("--side", choices=["top", "bottom"], default=None, help="探測面")
    ap.add_argument("--pad-types", nargs="*", default=None, help="smd thru_hole（預設兩者）")
    ap.add_argument("--quiet", action="store_true")
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    origin = args.origin
    if "," in origin:
        origin = [float(v) for v in origin.split(",")]
    try:
        board = load_board(args.board, origin=origin)
    except (OSError, KicadParseError) as exc:
        print(f"[kicad] 錯誤：{exc}", file=sys.stderr)
        return 1
    filtering = any(v is not None for v in (args.refs, args.nets, args.exclude_nets, args.side, args.pad_types))
    selected, excluded = None, []
    if filtering:
        flt = PadFilter(refs=args.refs or [], nets=args.nets or [], exclude_nets=args.exclude_nets or [],
                        side=args.side or "top", pad_types=args.pad_types or ["smd", "thru_hole"])
        selected, excluded = select_pads(board, flt)
    data = to_json_dict(board, selected)
    if filtering:
        data["selection"] = {"selected": [p.name for p in selected],
                             "excluded": [{"pad": n, "reason": r} for n, r in excluded]}
    for path in (args.json, args.csv, args.svg):
        if path:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
    if args.csv:
        write_csv(board, args.csv, selected)
    if args.svg:
        with open(args.svg, "w", encoding="utf-8") as f:
            f.write(board_svg(board, selected=selected, title=os.path.basename(args.board)))
    if not args.quiet:
        s = data["board"]
        print(f"[kicad] {s['source']}：格式 {s['format_version']}，板 {s['board_size_mm'][0]:.2f} × "
              f"{s['board_size_mm'][1]:.2f} × {s['thickness_mm']} mm，{s['footprints']} 個封裝 / {s['pads']} 個焊盤，"
              f"原點 {s['origin']['mode']}")
        for w in s["warnings"]:
            print(f"[kicad] 警告：{w}")
        pads = selected if selected is not None else board.pads()
        print(f"{'pad':<10}{'net':<26}{'x_mm':>9}{'y_mm':>9}{'ang':>8}  side")
        for p in pads:
            print(f"{p.name:<10}{p.net[:25]:<26}{p.pcb_xy[0]:9.3f}{p.pcb_xy[1]:9.3f}{p.angle:8.1f}  {p.side}")
        if filtering:
            print(f"[kicad] 選中 {len(selected)} 個，排除 {len(excluded)} 個")
        for path in (args.json, args.csv, args.svg):
            if path:
                print(f"[kicad] → {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
