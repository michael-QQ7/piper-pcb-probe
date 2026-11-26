"""端到端修正驗證（合成，KiCad 渲染）：已知板子擺放誤差 → 視覺能否估回來。

1. 以 KiCad 名義位置渲染板子，取得 H_img_from_pcb（相機 ↔ 名義 pcb 座標的「標定」）；
2. 施加真值擺放誤差 T_err（pcb 平面旋轉 θ + 平移 t）：影像以 H·T_err·H⁻¹ 變形，並加模糊 / 雜訊；
3. 對每個名義焊盤：ROI = 名義位置投影 ± 搜尋半徑（KiCad 引導，不經 YOLO）→ refine_blob；
4. estimate_corrections → 全域剛體修正，與 T_err 比較；逐點殘差統計。
結果只說明「幾何管線正確、量級合理」，不代表真實相機精度。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from ..calib import img_to_pcb, local_m_per_px
from ..correction import estimate_corrections
from ..interface import Calibration, ContactCandidate, ContactRules, apply_contact_rules
from ..refine.pads import refine_blob
from .kicad_render import check_rotation_convention, load_board, render_board


def _pad_extent_px(p, px_per_mm):
    w, h = p["size_mm"]
    return (w * px_per_mm, h * px_per_mm) if p.get("angle_mod90", 0) == 0 else (h * px_per_mm, w * px_per_mm)


def run(kicad_pcb: Path, px_per_mm: float = 15.0, theta_deg: float = 0.6, t_mm=(0.25, -0.15), blur: float = 0.8,
        noise: float = 3.0, search_mm: float = 0.6, seed: int = 0, classes=("test_point", "connector", "resistor",
                                                                             "capacitor", "other_component", "ic"),
        draw_bodies: bool = False) -> dict:
    import cv2

    rng = np.random.default_rng(seed)
    conv = check_rotation_convention(kicad_pcb)
    b = load_board(kicad_pcb, conv["best_sign"])
    img, meta = render_board(b, px_per_mm, rng, draw_bodies=draw_bodies)
    H = np.array(meta["H_img_from_pcb"])
    th = math.radians(theta_deg)
    T = np.array([[math.cos(th), -math.sin(th), t_mm[0] / 1e3], [math.sin(th), math.cos(th), t_mm[1] / 1e3], [0, 0, 1]])
    # 以板中心為旋轉中心較符合實際擺放；換算成繞原點的等效變換
    x0, y0, x1, y1 = meta["bbox_mm"]
    c = np.array([(x1 - x0) / 2e3, (y1 - y0) / 2e3])
    Tc = np.eye(3)
    Tc[:2, 2] = c
    Tci = np.eye(3)
    Tci[:2, 2] = -c
    T = Tc @ T @ Tci
    Wimg = H @ T @ np.linalg.inv(H)
    h, w = img.shape[:2]
    warped = cv2.warpPerspective(img, Wimg, (w, h), flags=cv2.INTER_LINEAR, borderValue=(25, 25, 25))
    if blur > 0:
        warped = cv2.GaussianBlur(warped, (0, 0), blur)
    warped = np.clip(warped + rng.normal(0, noise, warped.shape), 0, 255).astype(np.uint8)
    calib = Calibration("calibrated", H.tolist(), 0.0, local_m_per_px(H), "synthetic_exact")
    nominal, contacts = {}, []
    r = search_mm * px_per_mm
    rules = ContactRules(max_sigma_m=0.05e-3)
    for k, p in enumerate(meta["pads"]):
        if p["cls"] not in classes:
            continue
        name = f"{p['ref']}.{p['pad']}"
        nominal[name] = tuple(p["pcb_xy_m"])
        u, v = p["image_xy"]
        sx, sy = (np.array(p["size_mm"]) * px_per_mm / 2) + r
        roi = (u - sx, v - sy, u + sx, v + sy)
        ex = _pad_extent_px(p, px_per_mm)
        o = refine_blob(warped, roi, margin=0.0, expected_wh_px=ex)
        if o.center_xy is None:
            continue
        cc = ContactCandidate(f"c{k}", None, "pad", list(o.center_xy), o.center_std_px or 1.0, "opencv_refine", o.ok, "direct")
        contacts.append(apply_contact_rules(cc, calib, rules))
    corr, glob = estimate_corrections(nominal, contacts, calib, gate_m=0.8e-3, tol_m=0.08e-3)
    # 真值逐點位移（pcb）
    errs = []
    for tc in corr:
        if tc.status != "accepted":
            continue
        p_true = (T @ np.r_[tc.nominal_pcb_xy_m, 1])[:2]
        errs.append(float(np.linalg.norm(np.array(tc.observed_pcb_xy_m) - p_true)))
    res = {"synthetic": True, "board": Path(kicad_pcb).name, "px_per_mm": px_per_mm, "rotation_check": conv,
           "populated_bodies": draw_bodies, "classes": list(classes),
           "true": {"theta_deg_about_board_center": theta_deg, "t_mm": list(t_mm)},
           "targets": len(nominal), "candidates": len(contacts), "usable": int(sum(c.usable_for_probe for c in contacts)),
           "accepted": int(sum(t.status == "accepted" for t in corr)),
           "rejected": int(sum(t.status == "rejected" for t in corr)),
           "no_observation": int(sum(t.status == "no_observation" for t in corr)),
           "global": glob,
           "accepted_point_error_um": {"median": float(np.median(errs) * 1e6) if errs else None,
                                       "p95": float(np.percentile(errs, 95) * 1e6) if errs else None}}
    if glob:
        # 估計出的變換與真值在板中心處的差
        th_e = glob["theta_rad"]
        Te = np.array([[math.cos(th_e), -math.sin(th_e), glob["tx_m"]], [math.sin(th_e), math.cos(th_e), glob["ty_m"]], [0, 0, 1]])
        pc = np.r_[c, 1]
        res["global_error"] = {"theta_deg": math.degrees(th_e - math.atan2(T[1, 0], T[0, 0])),
                               "at_board_center_um": float(np.linalg.norm((Te @ pc - T @ pc)[:2]) * 1e6)}
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description="合成端到端修正驗證（KiCad 渲染）")
    ap.add_argument("kicad_pcb")
    ap.add_argument("--px-per-mm", type=float, default=15.0)
    ap.add_argument("--theta", type=float, default=0.6)
    ap.add_argument("--tx", type=float, default=0.25)
    ap.add_argument("--ty", type=float, default=-0.15)
    ap.add_argument("--bodies", action="store_true", help="渲染元件本體（焊盤被部分遮蓋）")
    ap.add_argument("--classes", nargs="*", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    kw = {"classes": tuple(a.classes)} if a.classes else {}
    r = run(Path(a.kicad_pcb), a.px_per_mm, a.theta, (a.tx, a.ty), draw_bodies=a.bodies, **kw)
    s = json.dumps(r, indent=2, ensure_ascii=False)
    if a.out:
        Path(a.out).write_text(s)
    print(s)


if __name__ == "__main__":
    main()
