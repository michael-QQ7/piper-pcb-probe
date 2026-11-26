"""KiCad `.kicad_pcb` → 合成俯視影像 + 標註 + 精確的 影像↔pcb 對應（不需安裝 KiCad）。

可行性驗證用途（docs/SYNTHETIC.md）：
  * 解析 S-expression：板框（Edge.Cuts）、封裝（位置 / 角度 / 位號）、焊盤（形狀 / 尺寸 / 層 / 鑽孔）、
    F.Cu 走線、F.SilkS 與 F.Fab 線段。
  * 2D 正射渲染頂面：阻焊、銅走線、外露焊盤（HASL / ENIG）、元件本體（由 F.Fab 外框估計）、絲印。
    沒有 3D 模型與真實材質 → 與實拍的領域差距很大，只適合：(a) 測試精定位 / 修正管線的幾何正確性；
    (b) 作為「預訓練補充」並且一律標記 synthetic、不可用於報告真實精度。
  * 輸出主工程 pcb 座標（原點 = 板框左下、y 向上、公尺）與 H_img_from_pcb，可模擬板子擺放誤差。

座標慣例（KiCad 6+ 檔案）：板座標 mm、y 向下；封裝 (at x y θ)；焊盤 (at x y θp) 的位置相對封裝、
在封裝未旋轉座標系中，θp 為絕對角度。旋轉方向用走線端點與焊盤中心的重合度自動驗證（`check_rotation_convention`）。
"""

from __future__ import annotations

import argparse
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# ------------------------------------------------------------------ S-expression
_TOK = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+')


def parse_sexpr(text: str):
    stack, cur = [], []
    for m in _TOK.finditer(text):
        t = m.group(0)
        if t == "(":
            stack.append(cur)
            cur = []
        elif t == ")":
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif t.startswith('"'):
            cur.append(t[1:-1].replace('\\"', '"'))
        else:
            cur.append(t)
    return cur[0]


def _find(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def _one(node, key, default=None):
    r = _find(node, key)
    return r[0] if r else default


def _f(v):
    return float(v)


@dataclass
class Pad:
    ref: str
    number: str
    kind: str              # smd / thru_hole / np_thru_hole / connect
    shape: str             # rect / roundrect / circle / oval / custom / trapezoid
    xy: tuple              # 板座標 mm（y 向下）
    size: tuple
    angle: float
    layers: list
    drill: float = 0.0


@dataclass
class Footprint:
    ref: str
    lib: str
    xy: tuple
    angle: float
    layer: str
    pads: list = field(default_factory=list)
    fab: list = field(default_factory=list)     # 板座標線段 [(x0,y0,x1,y1)]
    silk: list = field(default_factory=list)


def _rot(x, y, deg, sign):
    a = math.radians(deg) * sign
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def load_board(path: Path, sign: int = 1) -> dict:
    root = parse_sexpr(Path(path).read_text(encoding="utf-8", errors="replace"))
    edges = []
    for g in _find(root, "gr_line") + _find(root, "gr_rect") + _find(root, "gr_arc"):
        if _one(g, "layer") and _one(g, "layer")[1] == "Edge.Cuts":
            for k in ("start", "end", "mid"):
                p = _one(g, k)
                if p:
                    edges.append((_f(p[1]), _f(p[2])))
    fps = []
    for fp in _find(root, "footprint"):
        at = _one(fp, "at")
        fx, fy, fa = _f(at[1]), _f(at[2]), _f(at[3]) if len(at) > 3 else 0.0
        layer = _one(fp, "layer")[1]
        ref = ""
        for pr in _find(fp, "property"):
            if pr[1] == "Reference":
                ref = pr[2]
        for t in _find(fp, "fp_text"):
            if t[1] == "reference":
                ref = t[2]
        F = Footprint(ref, fp[1], (fx, fy), fa, layer)
        for p in _find(fp, "pad"):
            pat = _one(p, "at")
            px, py = _f(pat[1]), _f(pat[2])
            pa = _f(pat[3]) if len(pat) > 3 else 0.0
            rx, ry = _rot(px, py, fa, sign)
            sz = _one(p, "size")
            dr = _one(p, "drill")
            drill = 0.0
            if dr and len(dr) > 1:
                try:
                    drill = _f(dr[1] if dr[1] != "oval" else dr[2])
                except ValueError:
                    drill = 0.0
            lay = list((_one(p, "layers") or ["layers"])[1:])
            F.pads.append(Pad(ref, p[1], p[2], p[3], (fx + rx, fy + ry), (_f(sz[1]), _f(sz[2])) if sz else (0.0, 0.0), pa, lay, drill))
        for kind, lst in (("F.Fab", F.fab), ("F.SilkS", F.silk), ("B.Fab", F.fab), ("B.SilkS", F.silk)):
            for g in _find(fp, "fp_line") + _find(fp, "fp_rect"):
                if _one(g, "layer") and _one(g, "layer")[1] == kind:
                    s, e = _one(g, "start"), _one(g, "end")
                    x0, y0 = _rot(_f(s[1]), _f(s[2]), fa, sign)
                    x1, y1 = _rot(_f(e[1]), _f(e[2]), fa, sign)
                    if g[0] == "fp_rect":
                        xs, ys = (_f(s[1]), _f(e[1])), (_f(s[2]), _f(e[2]))
                        cs = [_rot(a, b, fa, sign) for a, b in ((xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1]))]
                        for i in range(4):
                            lst.append((fx + cs[i][0], fy + cs[i][1], fx + cs[(i + 1) % 4][0], fy + cs[(i + 1) % 4][1]))
                    else:
                        lst.append((fx + x0, fy + y0, fx + x1, fy + y1))
        fps.append(F)
    segs = []
    for s in _find(root, "segment"):
        if _one(s, "layer") and _one(s, "layer")[1] == "F.Cu":
            st, en, w = _one(s, "start"), _one(s, "end"), _one(s, "width")
            segs.append((_f(st[1]), _f(st[2]), _f(en[1]), _f(en[2]), _f(w[1]) if w else 0.2))
    vias = [(_f(_one(v, "at")[1]), _f(_one(v, "at")[2]), _f(_one(v, "size")[1])) for v in _find(root, "via")]
    if edges:
        e = np.array(edges)
        bbox = (e[:, 0].min(), e[:, 1].min(), e[:, 0].max(), e[:, 1].max())
    else:
        allp = np.array([p.xy for f in fps for p in f.pads])
        bbox = (allp[:, 0].min() - 2, allp[:, 1].min() - 2, allp[:, 0].max() + 2, allp[:, 1].max() + 2)
    return {"footprints": fps, "segments": segs, "vias": vias, "bbox_mm": tuple(float(v) for v in bbox), "sign": sign}


def check_rotation_convention(path: Path, tol: float = 0.02) -> dict:
    """比較兩種旋轉方向下，走線端點落在焊盤中心（tol mm 內）的數量，回傳較一致者。"""
    out = {}
    for sign in (1, -1):
        b = load_board(path, sign)
        pads = np.array([p.xy for f in b["footprints"] for p in f.pads if "F.Cu" in p.layers or "*.Cu" in p.layers])
        ends = np.array([(s[0], s[1]) for s in b["segments"]] + [(s[2], s[3]) for s in b["segments"]])
        if len(pads) == 0 or len(ends) == 0:
            out[sign] = 0
            continue
        d = np.min(np.linalg.norm(ends[:, None, :] - pads[None, :, :], axis=2), axis=1)
        out[sign] = int((d < tol).sum())
    return {"matches_sign+1": out[1], "matches_sign-1": out[-1], "best_sign": 1 if out[1] >= out[-1] else -1}


# ------------------------------------------------------------------ 渲染
REF_CLASS = [("TP", "test_point"), ("FID", "fiducial"), ("U", "ic"), ("IC", "ic"), ("R", "resistor"), ("C", "capacitor"),
             ("J", "connector"), ("P", "connector"), ("CN", "connector"), ("X", "connector")]


def ref_class(ref: str) -> str:
    m = re.match(r"^([A-Za-z]+)", ref or "")
    pre = m.group(1).upper() if m else ""
    for p, c in REF_CLASS:
        if pre == p:
            return c
    return "other_component"


def render_board(board: dict, px_per_mm: float = 20.0, rng: np.random.Generator | None = None, margin_mm: float = 3.0,
                 mask_bgr=(55, 115, 30), finish: str = "hasl", draw_bodies: bool = True) -> tuple[np.ndarray, dict]:
    import cv2

    rng = rng or np.random.default_rng(0)
    x0, y0, x1, y1 = board["bbox_mm"]
    ox, oy = x0 - margin_mm, y0 - margin_mm
    W = int(math.ceil((x1 - x0 + 2 * margin_mm) * px_per_mm))
    H = int(math.ceil((y1 - y0 + 2 * margin_mm) * px_per_mm))
    SH = 4  # 定點小數位

    def px(x, y):
        return (int(round((x - ox) * px_per_mm * 16)), int(round((y - oy) * px_per_mm * 16)))

    img = np.full((H, W, 3), 25, np.uint8)
    bx0, by0 = px(x0, y0)
    bx1, by1 = px(x1, y1)
    cv2.rectangle(img, (bx0 >> SH, by0 >> SH), (bx1 >> SH, by1 >> SH), mask_bgr, -1)
    trace = tuple(int(min(255, c * 1.3 + 12)) for c in mask_bgr)
    for (a, b, c, d, w) in board["segments"]:
        cv2.line(img, px(a, b), px(c, d), trace, max(1, int(w * px_per_mm)), cv2.LINE_AA, SH)
    pad_col = (185, 185, 180) if finish == "hasl" else (80, 175, 215)
    anns, pads_gt = [], []
    for f in board["footprints"]:
        if not f.layer.startswith("F."):
            continue
        cls = ref_class(f.ref)
        pts = []
        for p in f.pads:
            if not any(l in ("F.Cu", "*.Cu") for l in p.layers) or p.kind == "np_thru_hole":
                continue
            w, h = p.size
            a = math.radians(p.angle) * board["sign"]
            c, s = math.cos(a), math.sin(a)
            corners = [(p.xy[0] + dx * c + dy * s, p.xy[1] - dx * s + dy * c) for dx, dy in
                       ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
            poly = np.array([px(*q) for q in corners], np.int32)
            if p.shape in ("circle",) or (p.shape == "oval" and abs(w - h) < 1e-6):
                cx_, cy_ = px(*p.xy)
                cv2.circle(img, (cx_, cy_), int(w / 2 * px_per_mm * 16), pad_col, -1, cv2.LINE_AA, SH)
            else:
                cv2.fillPoly(img, [poly], pad_col, cv2.LINE_AA, SH)
            if p.drill > 0:
                cx_, cy_ = px(*p.xy)
                cv2.circle(img, (cx_, cy_), int(p.drill / 2 * px_per_mm * 16), (15, 15, 15), -1, cv2.LINE_AA, SH)
            pts += corners
            pads_gt.append({"ref": f.ref, "pad": p.number, "cls": cls, "xy_mm": p.xy, "size_mm": p.size, "shape": p.shape,
                            "angle_deg": p.angle, "angle_mod90": int(round(p.angle / 90.0)) % 2 if abs(p.angle / 90.0 - round(p.angle / 90.0)) < 1e-3 else -1})
        if draw_bodies and f.fab and cls not in ("test_point", "fiducial", "connector"):
            fab = np.array(f.fab)
            fx0, fy0 = fab[:, [0, 2]].min(), fab[:, [1, 3]].min()
            fx1, fy1 = fab[:, [0, 2]].max(), fab[:, [1, 3]].max()
            body = {"ic": (30, 30, 30), "resistor": (40, 40, 40), "capacitor": (110, 150, 175)}.get(cls, (60, 60, 70))
            if cls in ("resistor",):
                # 晶片電阻：本體只蓋中間，兩端電極外露
                sx, sy = fx1 - fx0, fy1 - fy0
                k = 0.25
                if sx >= sy:
                    fx0, fx1 = fx0 + k * sx, fx1 - k * sx
                else:
                    fy0, fy1 = fy0 + k * sy, fy1 - k * sy
            cv2.rectangle(img, px(fx0, fy0), px(fx1, fy1), body, -1, cv2.LINE_AA, SH)
            pts += [(fx0, fy0), (fx1, fy1)]
        for (a, b, c, d) in f.silk:
            cv2.line(img, px(a, b), px(c, d), (230, 230, 230), max(1, int(0.12 * px_per_mm)), cv2.LINE_AA, SH)
        if pts:
            q = np.array(pts)
            u0, v0 = (q.min(0) - [ox, oy]) * px_per_mm
            u1, v1 = (q.max(0) - [ox, oy]) * px_per_mm
            anns.append({"ref": f.ref, "cls": cls, "lib": f.lib, "bbox": [float(u0), float(v0), float(u1), float(v1)]})
    # 影像 ↔ 主工程 pcb 座標：x_pcb = (X - x0)/1000，y_pcb = (y1 - Y)/1000（y 翻轉）
    s = px_per_mm * 1000.0
    H_img_from_pcb = np.array([[s, 0, (x0 - ox) * px_per_mm], [0, -s, (y1 - oy) * px_per_mm], [0, 0, 1.0]])
    for p in pads_gt:
        p["pcb_xy_m"] = [(p["xy_mm"][0] - x0) / 1000.0, (y1 - p["xy_mm"][1]) / 1000.0]
        p["image_xy"] = [(p["xy_mm"][0] - ox) * px_per_mm, (p["xy_mm"][1] - oy) * px_per_mm]   # 像素中心 = 整數座標
    meta = {"synthetic": True, "px_per_mm": px_per_mm, "bbox_mm": board["bbox_mm"], "H_img_from_pcb": H_img_from_pcb.tolist(),
            "footprints": anns, "pads": pads_gt, "finish": finish, "mask_bgr": list(mask_bgr)}
    return img, meta


def main(argv=None):
    import cv2

    ap = argparse.ArgumentParser(description="KiCad PCB → 合成俯視影像 + 標註")
    ap.add_argument("kicad_pcb")
    ap.add_argument("--px-per-mm", type=float, default=20.0)
    ap.add_argument("--out", default="runs/kicad_synth")
    a = ap.parse_args(argv)
    conv = check_rotation_convention(Path(a.kicad_pcb))
    b = load_board(Path(a.kicad_pcb), conv["best_sign"])
    img, meta = render_board(b, a.px_per_mm)
    meta["rotation_check"] = conv
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = Path(a.kicad_pcb).stem
    cv2.imwrite(str(out / f"{stem}.png"), img)
    (out / f"{stem}.json").write_text(json.dumps(meta, default=float))
    print(json.dumps({"image": str(out / f"{stem}.png"), "size": img.shape[:2], "footprints": len(meta["footprints"]),
                      "pads": len(meta["pads"]), "rotation_check": conv}, ensure_ascii=False))


if __name__ == "__main__":
    main()
