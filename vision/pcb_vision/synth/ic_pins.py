"""程序化 IC 封裝 ROI 影像產生器（俯視），附「解析式真值」的引腳接觸點，用於：
  1. 驗證 OpenCV 精定位（refine/pins.py）的像素誤差；
  2. 訓練 / 比較 YOLO-Pose 引腳關鍵點模型（只驗證管線可行，不代表真實精度）。

幾何以 mm 定義在「封裝座標系」（原點 = 封裝中心，x 右、y 下），再經相似變換（px/mm、旋轉、平移）＋
小幅透視投影到影像。以 4 倍超取樣 + 定點小數繪製後 INTER_AREA 縮小，真值座標同步換算（像素中心 = 整數座標）。

接觸點約定（contact）：每根引腳「腳掌」（外側 foot_frac 長度）中心 = 其下方焊盤中心。tip = 引腳外端中點。
QFN：只有封裝邊緣外露的側焊盤可見，contact = 外露部分中心，accessible = partial。
BGA：頂面看不到焊球，不產生任何引腳標註，accessible = none。
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PACKAGES = {
    #        pitch(mm)            每邊腳數              邊數  本體寬(mm) 腳寬/pitch 可見腳長 腳掌比例 accessible
    "soic":  dict(pitch=[1.27], n=[4, 7, 8], sides=2, body_w=3.9, lw=0.33, ll=1.05, foot=0.6, acc="direct"),
    "ssop":  dict(pitch=[0.65], n=[8, 10, 14], sides=2, body_w=5.3, lw=0.45, ll=1.0, foot=0.6, acc="direct"),
    "tssop": dict(pitch=[0.65, 0.5], n=[7, 8, 10, 12], sides=2, body_w=4.4, lw=0.42, ll=1.0, foot=0.6, acc="direct"),
    "qfp":   dict(pitch=[0.8, 0.65, 0.5], n=[8, 10, 12], sides=4, body_w=None, lw=0.45, ll=1.0, foot=0.6, acc="direct"),
    "qfn":   dict(pitch=[0.65, 0.5], n=[4, 5, 6, 8], sides=4, body_w=None, lw=0.5, ll=0.18, foot=1.0, acc="partial"),
    "sot":   dict(pitch=[0.95], n=[3], sides=2, body_w=1.3, lw=0.42, ll=0.55, foot=0.7, acc="direct"),
    "dip":   dict(pitch=[2.54], n=[4, 7, 8], sides=2, body_w=6.35, lw=0.6, ll=1.0, foot=0.6, acc="direct"),
    "bga":   dict(pitch=[0.8], n=[8], sides=0, body_w=None, lw=0, ll=0, foot=0, acc="none"),
}
MASK_COLORS = {"green": (60, 120, 35), "blue": (110, 60, 20), "black": (30, 30, 30), "red": (40, 40, 140),
               "white": (215, 215, 210), "purple": (90, 40, 80)}
SS = 4  # 超取樣倍率


@dataclass
class Lead:
    side: int
    idx: int
    contact: tuple[float, float]
    tip: tuple[float, float]
    root: tuple[float, float]
    bbox: tuple[float, float, float, float]
    accessible: str


def _rect(cx, cy, w, h):
    return np.array([[cx - w / 2, cy - h / 2], [cx + w / 2, cy - h / 2], [cx + w / 2, cy + h / 2], [cx - w / 2, cy + h / 2]])


def package_geometry(pkg: str, rng: np.random.Generator) -> dict:
    """回傳封裝座標系（mm）中的本體、引腳、焊盤多邊形與真值點。"""
    p = PACKAGES[pkg]
    pitch = float(rng.choice(p["pitch"]))
    n = int(rng.choice(p["n"]))
    lw = p["lw"] * pitch if pkg not in ("sot", "dip") else p["lw"]
    ll, foot = p["ll"], p["foot"]
    if pkg in ("qfp", "qfn", "bga"):
        bw = bh = n * pitch + (1.0 if pkg != "bga" else 1.6)
    elif pkg == "sot":
        bw, bh = 2.9, p["body_w"]
    else:
        bw, bh = n * pitch + 0.5, p["body_w"]
    leads, pads, lead_polys = [], [], []
    sides = {2: [1, 3], 4: [0, 1, 2, 3], 0: []}[p["sides"]]   # 0=右 1=下 2=左 3=上
    for side in sides:
        if pkg == "sot":
            xs = [-pitch, pitch] if side == 1 else [0.0]
        else:
            m = n
            xs = [(i - (m - 1) / 2) * pitch for i in range(m)]
        half = (bh / 2) if side in (1, 3) else (bw / 2)
        for i, t in enumerate(xs):
            # 先在「朝下（side=1）」的局部座標算，再旋轉到該邊
            if pkg == "qfn":
                inner = half - 0.35
                lead = _rect(t, (inner + half + ll) / 2, lw, (half + ll) - inner)
                contact_l = (t, half + ll / 2)
                tip_l = (t, half + ll)
                root_l = (t, half)
                pad = _rect(t, half + ll / 2 - 0.05, lw * 1.1, ll + 0.5)
            else:
                lead = _rect(t, half + ll / 2, lw, ll)
                fl = foot * ll
                contact_l = (t, half + ll - fl / 2)
                tip_l = (t, half + ll)
                root_l = (t, half)
                pad = _rect(t, half + ll - fl / 2 + 0.05, lw + 0.12, fl + 0.45)
            ang = {1: 0.0, 2: math.pi / 2, 3: math.pi, 0: -math.pi / 2}[side]
            R = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
            rot = lambda q: (R @ np.asarray(q, float).T).T  # noqa: E731
            lead_polys.append(rot(lead))
            pads.append(rot(pad))
            leads.append(dict(side=side, idx=i, contact=rot(contact_l), tip=rot(tip_l), root=rot(root_l)))
    return dict(pkg=pkg, pitch=pitch, n=n, body=_rect(0, 0, bw, bh), body_wh=(bw, bh), leads=leads,
                lead_polys=lead_polys, pads=pads, accessible=p["acc"])


def _texture(h, w, base, rng, amp=10.0, scale=8):
    import cv2

    small = rng.normal(0, amp, (max(h // scale, 2), max(w // scale, 2), 3))
    noise = cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)
    return np.clip(np.array(base, float)[None, None, :] + noise, 0, 255)


def render(pkg: str, rng: np.random.Generator, size: int = 384, px_per_mm: float | None = None,
           tilt: float = 0.03, mask_color: str | None = None) -> tuple[np.ndarray, dict]:
    import cv2

    g = package_geometry(pkg, rng)
    bw, bh = g["body_wh"]
    extent = max(bw, bh) + 2 * (PACKAGES[pkg]["ll"] + 0.6)
    if px_per_mm is None:
        lo = 6.0 / g["pitch"] if g["pitch"] < 1 else 10.0      # 至少約 6 px / pitch
        px_per_mm = float(rng.uniform(lo, max(lo * 1.05, 0.85 * size / extent)))
    theta = float(rng.uniform(-math.pi, math.pi))
    c = np.array([size / 2, size / 2]) + rng.uniform(-0.08, 0.08, 2) * size
    A = px_per_mm * np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
    H = np.eye(3)
    H[:2, :2], H[:2, 2] = A, c
    # 小幅透視（相機傾斜）
    P = np.eye(3)
    P[2, :2] = rng.uniform(-tilt, tilt, 2) / size
    H = P @ H

    def proj(q):
        q = np.asarray(q, float).reshape(-1, 2)
        v = np.c_[q, np.ones(len(q))] @ H.T
        return v[:, :2] / v[:, 2:3]

    S = size * SS
    mc = mask_color or str(rng.choice(list(MASK_COLORS)))
    img = _texture(S, S, MASK_COLORS[mc], rng, amp=8, scale=32)
    to_canvas = lambda q: np.round((proj(q) * SS + (SS - 1) / 2) * 16).astype(np.int32)  # noqa: E731
    # 走線與絲印
    for _ in range(int(rng.integers(3, 9))):
        a, b = rng.uniform(-extent, extent, 2), rng.uniform(-extent, extent, 2)
        col = [min(255, v * 1.35 + 15) for v in MASK_COLORS[mc]]
        cv2.line(img, tuple(int(v) for v in to_canvas(a)[0] // 16), tuple(int(v) for v in to_canvas(b)[0] // 16),
                 col, int(SS * px_per_mm * rng.uniform(0.15, 0.3)))
    silk = (235, 235, 235) if mc != "white" else (30, 30, 30)
    cv2.polylines(img, [to_canvas(_rect(0, 0, bw + 2 * (PACKAGES[pkg]["ll"] + 0.75), bh + 2 * (PACKAGES[pkg]["ll"] + 0.75)))],
                  True, silk, max(1, int(SS * px_per_mm * 0.12)), cv2.LINE_AA, 4)
    finish = str(rng.choice(["hasl", "enig"]))
    pad_col = (185, 185, 180) if finish == "hasl" else (80, 175, 215)
    for pd in g["pads"]:
        cv2.fillPoly(img, [to_canvas(pd)], pad_col, cv2.LINE_AA, 4)
    lead_col = np.array([205, 205, 200]) * rng.uniform(0.85, 1.1)
    for lp in g["lead_polys"]:
        cv2.fillPoly(img, [to_canvas(lp)], [float(v) for v in np.clip(lead_col, 0, 255)], cv2.LINE_AA, 4)
    body_col = float(rng.uniform(18, 45))
    cv2.fillPoly(img, [to_canvas(g["body"])], (body_col,) * 3, cv2.LINE_AA, 4)
    if pkg != "bga":
        dot = proj([[-bw / 2 + 0.5, -bh / 2 + 0.5]])[0] * SS
        cv2.circle(img, (int(dot[0]), int(dot[1])), int(SS * px_per_mm * 0.25), (body_col + 25,) * 3, -1, cv2.LINE_AA)
    img = cv2.resize(img.astype(np.uint8), (size, size), interpolation=cv2.INTER_AREA).astype(np.float32)
    # 光度擾動：高光、模糊、雜訊
    if rng.random() < 0.5:
        yy, xx = np.mgrid[0:size, 0:size]
        cx, cy, s = rng.uniform(0, size), rng.uniform(0, size), rng.uniform(0.1, 0.3) * size
        img += (rng.uniform(30, 90) * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * s * s)))[..., None]
    sig = float(rng.uniform(0, 1.2))
    if sig > 0.3:
        img = cv2.GaussianBlur(img, (0, 0), sig)
    img = np.clip(img * rng.uniform(0.75, 1.2) + rng.normal(0, rng.uniform(1, 5), img.shape), 0, 255).astype(np.uint8)

    leads = []
    for ld, lp in zip(g["leads"], g["lead_polys"]):
        poly = proj(lp)
        x0, y0 = poly.min(0)
        x1, y1 = poly.max(0)
        leads.append(Lead(ld["side"], ld["idx"], tuple(proj(ld["contact"])[0]), tuple(proj(ld["tip"])[0]),
                          tuple(proj(ld["root"])[0]), (x0, y0, x1, y1), g["accessible"]))
    body = proj(g["body"])
    meta = dict(package=pkg, pitch_mm=g["pitch"], n_per_side=g["n"], px_per_mm=px_per_mm, theta_rad=theta,
                mask_color=mc, finish=finish, blur_sigma=sig, accessible=g["accessible"], body_poly=body.tolist(),
                body_bbox=[float(body[:, 0].min()), float(body[:, 1].min()), float(body[:, 0].max()), float(body[:, 1].max())],
                leads=[dict(side=l.side, idx=l.idx, contact=l.contact, tip=l.tip, root=l.root, bbox=l.bbox) for l in leads],
                synthetic=True)
    return img, meta


def generate(out_dir: Path, n: int, seed: int = 0, size: int = 384, packages: list[str] | None = None,
             split_names=("train", "val", "test"), ratios=(0.7, 0.15, 0.15)) -> Path:
    """產生 YOLO-Pose 資料集（類別 pin_lead，關鍵點 [contact, tip]）與逐張真值 JSON。"""
    import cv2

    from ..data.formats import write_data_yaml

    rng = np.random.default_rng(seed)
    pk = packages or list(PACKAGES)
    out_dir = Path(out_dir)
    counts = {s: 0 for s in split_names}
    for i in range(n):
        r = rng.random()
        sp = split_names[0] if r < ratios[0] else (split_names[1] if r < ratios[0] + ratios[1] else split_names[2])
        pkg = pk[i % len(pk)]
        img, meta = render(pkg, rng, size)
        stem = f"synth_{pkg}_{i:05d}"
        (out_dir / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out_dir / "labels" / sp).mkdir(parents=True, exist_ok=True)
        (out_dir / "gt" / sp).mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_dir / "images" / sp / f"{stem}.png"), img)
        lines = []
        for ld in meta["leads"]:
            x0, y0, x1, y1 = ld["bbox"]
            pad = 1.0
            x0, y0, x1, y1 = max(x0 - pad, 0), max(y0 - pad, 0), min(x1 + pad, size), min(y1 + pad, size)
            k = []
            for q in (ld["contact"], ld["tip"]):
                inside = 0 <= q[0] < size and 0 <= q[1] < size
                k += [q[0] / size, q[1] / size, 2] if inside else [0, 0, 0]
            lines.append("0 %.6f %.6f %.6f %.6f " % ((x0 + x1) / 2 / size, (y0 + y1) / 2 / size, (x1 - x0) / size,
                                                     (y1 - y0) / size) + " ".join(f"{v:.6f}" if j % 3 != 2 else str(int(v))
                                                                                   for j, v in enumerate(k)))
        (out_dir / "labels" / sp / f"{stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
        (out_dir / "gt" / sp / f"{stem}.json").write_text(json.dumps(meta, default=float))
        counts[sp] += 1
    write_data_yaml(out_dir / "data.yaml", out_dir, ["pin_lead"], kpt_shape=[2, 3], flip_idx=[0, 1],
                    extra={"synthetic": True, "generator": "pcb_vision.synth.ic_pins", "seed": seed, "counts": counts})
    return out_dir / "data.yaml"


def main(argv=None):
    ap = argparse.ArgumentParser(description="產生合成 IC 引腳 ROI 資料集（YOLO-Pose + 真值 JSON）")
    ap.add_argument("--out", default="data/built/synth_pins")
    ap.add_argument("--n", type=int, default=600)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--size", type=int, default=384)
    a = ap.parse_args(argv)
    print(generate(Path(a.out), a.n, a.seed, a.size))


if __name__ == "__main__":
    main()
