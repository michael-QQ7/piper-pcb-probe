"""PCB 標定命令列（不需要 ROS）：

  # 由 KiCad 基準點（pcb 座標）+ 量測值（base 座標）擬合 T_base_pcb
  python3 -m pcb_probe.calibration_cli fit --board boards/pcb_demo.kicad_pcb --fiducials FID1 FID2 FID3 \\
      --measured calib/pcb_demo_measured_synthetic.yaml --out calib/pcb_demo_fiducial.yaml [--method planar]

  # 手動位姿（量測 / 圖面值）
  python3 -m pcb_probe.calibration_cli manual --xyz 0.22 -0.04 0.0216 --rpy 0 0 0 --out calib/manual.yaml

  # 產生「合成」量測資料（演示 / 測試用：名義位姿 + 雜訊；檔案標 synthetic: true，不可當實測）
  python3 -m pcb_probe.calibration_cli synth --board boards/pcb_demo.kicad_pcb --fiducials FID1 FID2 FID3 \\
      --xyz 0.2204 -0.0397 0.0216 --rpy 0 0 0.005 --noise 0.00002 --seed 7 --out calib/measured.yaml

路徑：輸入檔先找目前目錄，再找 config/（pcb_probe 設定根目錄）；輸出檔相對目前目錄。
量測檔格式：measured: {FID1: [x, y, z], ...}（m，base 座標）；synthetic: true|false。
"""

import argparse
import os
import sys

import numpy as np
import yaml

from . import geometry as g
from .calibration import Calibration, CalibrationError, ManualFiducials, calibrate_fiducials
from .config import config_root
from .kicad_pcb import load_board


def _path(p, must_exist=True):
    """輸入檔：先找目前目錄，再找 config/；輸出檔（must_exist=False）：一律相對目前目錄（不寫進安裝目錄）。"""
    if os.path.isabs(p) or not must_exist or os.path.exists(p):
        return p
    return os.path.join(config_root(), p)


def fiducial_points(board_path, names, side="top"):
    """KiCad 基準點 → pcb 座標（m）。正面 z=0；反面 z=−板厚。"""
    b = load_board(_path(board_path))
    out = {}
    for n in names:
        fp = b.footprint(n)
        z = 0.0 if side == "top" else -b.thickness_mm / 1000.0
        out[n] = [fp.pcb_xy[0] / 1000.0, fp.pcb_xy[1] / 1000.0, z]
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit")
    f.add_argument("--board", required=True)
    f.add_argument("--fiducials", nargs="+", required=True)
    f.add_argument("--measured", required=True)
    f.add_argument("--out", required=True)
    f.add_argument("--method", choices=["fiducial", "planar"], default="fiducial")
    f.add_argument("--max-rms", type=float, default=0.0005)
    f.add_argument("--max-residual", type=float, default=0.001)
    f.add_argument("--name", default="")
    m = sub.add_parser("manual")
    m.add_argument("--xyz", nargs=3, type=float, required=True)
    m.add_argument("--rpy", nargs=3, type=float, default=[0.0, 0.0, 0.0])
    m.add_argument("--out", required=True)
    m.add_argument("--name", default="manual")
    s = sub.add_parser("synth")
    s.add_argument("--board", required=True)
    s.add_argument("--fiducials", nargs="+", required=True)
    s.add_argument("--xyz", nargs=3, type=float, required=True)
    s.add_argument("--rpy", nargs=3, type=float, default=[0.0, 0.0, 0.0])
    s.add_argument("--noise", type=float, default=2e-5)
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--out", required=True)
    args = ap.parse_args(argv)

    if args.cmd == "manual":
        cal = Calibration(name=args.name, method="manual", t_base_pcb=g.tf_from_xyz_rpy(args.xyz, args.rpy),
                          source="manual")
        out = _path(args.out, must_exist=False)
        cal.save(out)
        print(f"[calib] manual → {out}")
        return 0

    pts = fiducial_points(args.board, args.fiducials)
    if args.cmd == "synth":
        t = g.tf_from_xyz_rpy(args.xyz, args.rpy)
        rng = np.random.default_rng(args.seed)
        meas = {n: (t @ np.append(p, 1.0))[:3] + rng.normal(0.0, args.noise, 3) for n, p in pts.items()}
        out = _path(args.out, must_exist=False)
        with open(out, "w", encoding="utf-8") as fh:
            fh.write("# ⚠ 合成量測資料（synthetic）：由下方 truth 位姿 + 常態雜訊產生，只供演示與測試，不是實際量測。\n")
            yaml.safe_dump({"synthetic": True, "frame": "base_link (base_frame)", "units": "m",
                            "truth": {"xyz": args.xyz, "rpy": args.rpy, "noise_std_m": args.noise, "seed": args.seed},
                            "measured": {n: [round(float(v), 9) for v in xyz] for n, xyz in meas.items()}},
                           fh, allow_unicode=True, sort_keys=False)
        print(f"[calib] 合成量測 → {out}")
        return 0

    mpath = _path(args.measured)
    with open(mpath, encoding="utf-8") as fh:
        md = yaml.safe_load(fh) or {}
    synthetic = bool(md.get("synthetic", False))
    try:
        cal = calibrate_fiducials(args.name or os.path.splitext(os.path.basename(args.out))[0], pts,
                                  ManualFiducials(md.get("measured")), method=args.method, max_rms=args.max_rms,
                                  max_residual=args.max_residual, synthetic=synthetic,
                                  notes=f"board={args.board}; measured={args.measured}")
    except CalibrationError as exc:
        print(f"[calib] 失敗：{exc.args[0]}", file=sys.stderr)
        return 2
    out = _path(args.out, must_exist=False)
    cal.save(out)
    xyz, rpy = cal.xyz_rpy()
    q = cal.quality
    print(f"[calib] {cal.method}：{len(pts)} 點，RMS {q['rms_m'] * 1e6:.1f} µm，最大 {q['max_m'] * 1e6:.1f} µm"
          f"{'（合成資料）' if synthetic else ''}")
    print(f"[calib] T_base_pcb xyz={[round(v, 6) for v in xyz]} rpy={[round(v, 6) for v in rpy]} → {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
