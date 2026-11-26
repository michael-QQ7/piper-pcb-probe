"""焊盤 / 測試點 / 基準點 / 探針針尖的幾何精定位。

* refine_blob：ROI 內找「最靠近 ROI 中心」的金屬區塊 → 子像素加權質心、等效圓半徑、圓度、
  （圓形目標）最小平方擬圓圓心。測試點與 fiducial 用擬圓圓心；矩形焊盤用加權質心。
* refine_probe_tip：在 ROI 內、沿已知（由機械臂運動學投影得到的）探針軸方向，找輪廓最遠點作為針尖。
  只用於「TCP 視覺驗證」，不參與 PCB 目標定位。
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from .pins import metal_mask


@dataclass
class BlobObs:
    ok: bool
    reasons: list
    center_xy: tuple[float, float] | None = None
    circle_xy: tuple[float, float] | None = None
    radius_px: float | None = None
    circularity: float | None = None
    area_px: float | None = None
    center_std_px: float | None = None

    def to_dict(self):
        return asdict(self)


def _fit_circle(pts: np.ndarray):
    """代數最小平方擬圓（Kasa）。"""
    x, y = pts[:, 0], pts[:, 1]
    A = np.c_[2 * x, 2 * y, np.ones_like(x)]
    b = x ** 2 + y ** 2
    (cx, cy, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    return cx, cy, math.sqrt(max(c + cx ** 2 + cy ** 2, 0))


def noise_sigma_w(v: np.ndarray, mask: np.ndarray, t: float) -> float:
    """以非金屬區 V 通道的 MAD 估計影像雜訊，換算到 metal_mask 的權重單位。"""
    bg = v[mask == 0]
    if bg.size < 20:
        bg = v.ravel()
    mad = float(np.median(np.abs(bg - np.median(bg))))
    return 1.4826 * max(mad, 0.5) / max(255.0 - 0.85 * t, 1.0)


def centroid_sigma(xs, ys, ws, sigma_w: float) -> float:
    """加權質心的 1σ（雜訊傳播，取 x、y 的均方根），另加 0.05 px 系統項。"""
    S = ws.sum()
    mx, my = (xs * ws).sum() / S, (ys * ws).sum() / S
    sx = sigma_w * math.sqrt(((xs - mx) ** 2).sum()) / S
    sy = sigma_w * math.sqrt(((ys - my) ** 2).sum()) / S
    return float(math.hypot(sx, sy) / math.sqrt(2) + 0.05)


def refine_blob(bgr: np.ndarray, roi_xyxy, margin: float = 0.5, min_area: int = 4, expect_round: bool = False,
                expected_wh_px: tuple[float, float] | None = None, open_px: int = 1) -> BlobObs:
    """expected_wh_px：已知焊盤在影像中的外接尺寸（KiCad 焊盤尺寸 × 比例）→ 以此大小的視窗迭代質心，
    降低絲印黏連、元件本體部分遮蓋造成的偏移。"""
    import cv2

    H, W = bgr.shape[:2]
    x0, y0, x1, y1 = roi_xyxy
    m = margin * max(x1 - x0, y1 - y0)
    cx0, cy0 = int(max(0, x0 - m)), int(max(0, y0 - m))
    cx1, cy1 = int(min(W, x1 + m + 1)), int(min(H, y1 + m + 1))
    crop = bgr[cy0:cy1, cx0:cx1]
    if crop.size == 0:
        return BlobObs(False, ["roi_empty"])
    mask, wt, t = metal_mask(crop)
    v = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)[..., 2].astype(np.float32)
    sig_w = noise_sigma_w(v, mask, t)
    if open_px:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2 * open_px + 1, 2 * open_px + 1), np.uint8))
        wt = wt * mask
    n, lab, st, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
    rc = np.array([(x0 + x1) / 2 - cx0, (y0 + y1) / 2 - cy0])
    best, bd = None, 1e9
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < min_area:
            continue
        d = np.linalg.norm(cen[i] - rc)
        if d < bd:
            best, bd = i, d
    if best is None:
        return BlobObs(False, ["no_metal_blob"])
    comp = lab == best
    w = wt * comp
    ys, xs = np.nonzero(comp)
    ws = w[ys, xs] + 1e-6
    mx, my = float((xs * ws).sum() / ws.sum()), float((ys * ws).sum() / ws.sum())
    if expected_wh_px:
        hw, hh = expected_wh_px[0] / 2 + 1.5, expected_wh_px[1] / 2 + 1.5
        for _ in range(4):
            yy, xx = np.nonzero(wt > 0)
            sel = (np.abs(xx - mx) <= hw) & (np.abs(yy - my) <= hh)
            if sel.sum() < min_area:
                break
            xs, ys = xx[sel], yy[sel]
            ws = wt[ys, xs] + 1e-6
            mx, my = float((xs * ws).sum() / ws.sum()), float((ys * ws).sum() / ws.sum())
        comp = np.zeros_like(comp)
        comp[ys, xs] = True
    area = float(comp.sum())
    cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    c = max(cnts, key=cv2.contourArea)
    per = cv2.arcLength(c, True)
    circ = float(4 * math.pi * area / max(per * per, 1e-9))
    reasons = []
    out = BlobObs(True, reasons, (mx + cx0, my + cy0), None, math.sqrt(area / math.pi), circ, area,
                  centroid_sigma(xs, ys, ws, sig_w))
    if len(c) >= 6:
        ccx, ccy, r = _fit_circle(c[:, 0, :].astype(float))
        out.circle_xy, out.radius_px = (ccx + cx0, ccy + cy0), r
    if expect_round and circ < 0.7:
        reasons.append(f"not_round:{circ:.2f}")
    if bd > 0.5 * max(x1 - x0, y1 - y0):
        reasons.append("blob_far_from_roi_center")
    touches = xs.min() == 0 or ys.min() == 0 or xs.max() == crop.shape[1] - 1 or ys.max() == crop.shape[0] - 1
    if touches:
        reasons.append("blob_touches_crop_border")
    out.ok = not reasons
    return out


def refine_probe_tip(bgr: np.ndarray, roi_xyxy, axis_xy: tuple[float, float], dark_probe: bool = False) -> BlobObs:
    """axis_xy：影像中「沿探針指向針尖」的單位向量（由 TCP 位姿投影得到）。"""
    import cv2

    x0, y0, x1, y1 = (int(round(v)) for v in roi_xyxy)
    crop = bgr[max(y0, 0):y1, max(x0, 0):x1]
    if crop.size == 0:
        return BlobObs(False, ["roi_empty"])
    g = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    _, m = cv2.threshold(g, 0, 255, (cv2.THRESH_BINARY_INV if dark_probe else cv2.THRESH_BINARY) + cv2.THRESH_OTSU)
    n, lab, st, _ = cv2.connectedComponentsWithStats((m > 0).astype(np.uint8))
    if n < 2:
        return BlobObs(False, ["no_probe_blob"])
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    ys, xs = np.nonzero(lab == k)
    a = np.asarray(axis_xy, float)
    a /= np.linalg.norm(a) + 1e-12
    proj = xs * a[0] + ys * a[1]
    far = proj >= np.percentile(proj, 99.5)
    tx, ty = float(xs[far].mean()), float(ys[far].mean())
    return BlobObs(True, [], (tx + max(x0, 0), ty + max(y0, 0)), None, None, None, float(len(xs)), 0.5)
