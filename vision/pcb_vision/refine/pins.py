"""IC 外露引腳精定位（俯視、ROI 級）。

輸入：BGR 影像、IC 的 ROI（YOLO 框，可以偏大 / 偏移）、可選的先驗（pitch_px、每邊腳數，來自 KiCad + 標定比例）。
輸出：每根引腳的接觸點（子像素）、腳尖、軸向、寬度，以及整體品質旗標。

步驟（引腳優先，不依賴本體顏色；黑色阻焊也能用）：
  1. 金屬遮罩：亮且低飽和（錫 / 銀）或金色色相（ENIG），閾值由 ROI 內 Otsu 自動決定。
  2. 連通元件 → 去掉細長的絲印線 / 走線 → 以元件主軸角度（mod 90°）直方圖估計封裝方向 θ。
  3. 旋轉到封裝對齊座標系；依元件相對中心的位置與主軸方向分成 4 邊。
  4. 每一邊取帶狀區，沿邊方向做強度投影 → 自相關估計 pitch → 峰值 → 視窗內質心（子像素橫向位置）。
  5. 縱向（沿引腳）：視窗內金屬的 5% / 95% 分位 = root / outer；contact = root + contact_frac·(outer − root)。
  6. 品質：pitch 變異係數、腳數與先驗一致性、對比度；任何一項不過 → ok = False（任務層不得使用）。

⚠ 縱向接觸位置是「約定」（contact_frac，依封裝 / footprint 而定），橫向位置才是本方法真正量到的量；
  細間距（0.5 mm）的風險主要在橫向。合成資料上的誤差只代表演算法自洽，不代表真實精度。
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

CONTACT_FRAC = {"gull_wing": 0.55, "no_lead": 0.25, "through_hole": 0.5, "unknown": 0.5}
SIDE_NAMES = {0: "right", 1: "bottom", 2: "left", 3: "top"}


@dataclass
class LeadObs:
    side: str
    index: int
    contact_xy: tuple[float, float]
    tip_xy: tuple[float, float]
    root_xy: tuple[float, float]
    axis: tuple[float, float]           # 由本體指向外的單位向量（影像座標）
    width_px: float
    length_px: float
    lateral_std_px: float               # 橫向質心的估計不確定度（由視窗內分布寬度與總權重推得）
    score: float


@dataclass
class PinRefineResult:
    ok: bool
    reasons: list[str]
    theta_deg: float | None = None
    pitch_px: dict = field(default_factory=dict)       # side → pitch
    pitch_cv: dict = field(default_factory=dict)
    leads: list[LeadObs] = field(default_factory=list)
    roi_xyxy: tuple[float, float, float, float] | None = None
    metal_threshold: float | None = None

    def to_dict(self) -> dict:
        d = asdict(self)
        d["n_leads"] = len(self.leads)
        return d


def metal_mask(bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """回傳 (二值遮罩, 權重 0–1, V 閾值)。"""
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0].astype(np.float32), hsv[..., 1].astype(np.float32), hsv[..., 2].astype(np.float32)
    t, _ = cv2.threshold(hsv[..., 2], 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    t = float(max(t, np.percentile(v, 60)))
    silver = (v > t) & (s < 90)
    gold = (h >= 8) & (h <= 35) & (s > 60) & (v > max(t * 0.8, 110))
    m = silver | gold
    w = np.clip((v - t * 0.85) / max(255 - t * 0.85, 1), 0, 1) * m
    return m.astype(np.uint8), w.astype(np.float32), t


def _components(mask: np.ndarray, min_area: int, max_len: float):
    import cv2

    n, lab, st, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):
        a = st[i, cv2.CC_STAT_AREA]
        if a < min_area:
            continue
        ys, xs = np.nonzero(lab == i)
        pts = np.c_[xs, ys].astype(np.float32)
        (cx, cy), (rw, rh), ang = cv2.minAreaRect(pts)
        L, W = max(rw, rh), max(min(rw, rh), 1.0)
        if L > max_len or (L / W > 12 and W < 3):      # 絲印 / 走線：過長或細長
            continue
        major = ang if rw >= rh else ang + 90.0
        out.append(dict(label=i, area=a, cx=cx, cy=cy, L=L, W=W, major=major % 180.0))
    return out, lab


def _dominant_angle(comps) -> float | None:
    if not comps:
        return None
    # 角度 mod 90，用倍角向量平均避免 0/90 附近的環繞問題
    vs = np.array([[math.cos(math.radians(c["major"] % 90 * 4)), math.sin(math.radians(c["major"] % 90 * 4))] for c in comps])
    wts = np.array([c["area"] for c in comps], float)
    m = (vs * wts[:, None]).sum(0)
    return math.degrees(math.atan2(m[1], m[0])) / 4.0


def _pitch_autocorr(p: np.ndarray, prior: float | None) -> float | None:
    p = p - p.mean()
    if np.allclose(p, 0):
        return None
    ac = np.correlate(p, p, mode="full")[len(p) - 1:]
    ac /= ac[0] + 1e-9
    lo = 3
    hi = len(ac) // 2
    if prior:
        lo, hi = max(3, int(prior * 0.7)), min(len(ac) - 2, int(prior * 1.3) + 1)
    if hi <= lo + 1:
        return None
    k = lo + int(np.argmax(ac[lo:hi]))
    if ac[k] < 0.15:
        return None
    if 0 < k < len(ac) - 1:   # 拋物線內插
        y0, y1, y2 = ac[k - 1], ac[k], ac[k + 1]
        den = y0 - 2 * y1 + y2
        if abs(den) > 1e-9:
            return k + 0.5 * (y0 - y2) / den
    return float(k)


def _filter_side(cents, v_r, horiz_row, outward_pos, t_metal):
    """物理約束過濾一邊的候選引腳：(a) 根部內側為暗色本體 (b) 根部位置 / 長度一致 (c) 橫向落在等間距網格。"""
    keep = []
    H, W = v_r.shape
    sgn = 1.0 if outward_pos else -1.0
    for c in cents:
        lat, var, root_b, outer_b, wsum, win = c
        vals = []
        for dpx in (2.0, 3.5, 5.0):
            b = root_b - sgn * dpx
            x, y = (lat, b) if horiz_row else (b, lat)
            xi, yi = int(round(x)), int(round(y))
            if 0 <= xi < W and 0 <= yi < H:
                vals.append(v_r[yi, xi])
        if vals and float(np.median(vals)) < 0.65 * t_metal:
            keep.append(c)
    if len(keep) >= 3:
        roots = np.array([c[2] for c in keep])
        lens = np.array([abs(c[3] - c[2]) for c in keep])
        mr, ml = np.median(roots), np.median(lens)
        keep = [c for c, r, L in zip(keep, roots, lens)
                if abs(r - mr) <= max(3.0, 0.35 * ml) and 0.4 * ml <= L <= 2.0 * ml]
    if len(keep) >= 3:
        mus = np.sort(np.array([c[0] for c in keep]))
        p = float(np.median(np.diff(mus)))
        if p > 2:
            k = np.round((mus - mus[0]) / p)
            A = np.c_[np.ones_like(k), k]
            coef, *_ = np.linalg.lstsq(A, mus, rcond=None)
            res_ = np.abs(mus - A @ coef)
            good = set(np.round(mus[res_ <= 0.25 * coef[1]], 6))
            keep = [c for c in keep if round(c[0], 6) in good]
    return keep


def _estimate_body(v_r: np.ndarray, t_metal: float, ccx: float, ccy: float, roi_area: float):
    """暗色本體：含 ROI 中心（或最近）的暗色連通區，回傳 (x0, y0, x1, y1)（2–98 分位）；分不出來回傳 None。"""
    import cv2

    dark = (v_r < 0.65 * t_metal).astype(np.uint8)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(dark, connectivity=4)
    if n < 2:
        return None
    H, W = dark.shape
    xi, yi = int(round(ccx)), int(round(ccy))
    k = lab[yi, xi] if 0 <= yi < H and 0 <= xi < W else 0
    if k == 0:
        d = np.hypot(cen[1:, 0] - ccx, cen[1:, 1] - ccy)
        k = 1 + int(np.argmin(d))
    if st[k, cv2.CC_STAT_AREA] < 0.15 * roi_area:
        return None
    ys, xs = np.nonzero(lab == k)
    bx0, bx1 = np.percentile(xs, [2, 98])
    by0, by1 = np.percentile(ys, [2, 98])
    # 暗區碰到裁切邊界（≥ 3 邊）→ 板子本身是暗色（黑阻焊等），本體分不出來
    border = sum([xs.min() <= 1, ys.min() <= 1, xs.max() >= W - 2, ys.max() >= H - 2])
    if border >= 3 or (bx1 - bx0) * (by1 - by0) > 4.0 * roi_area:
        return None
    return float(bx0), float(by0), float(bx1), float(by1)


def _check_body_edge(cents, body, sd, horiz_row):
    """引腳根部必須貼著本體對應邊、外端在本體之外、橫向落在本體範圍內（排除本體上的白色印字、遠處雜點）。"""
    bx0, by0, bx1, by1 = body
    edge = {0: bx1, 1: by1, 2: bx0, 3: by0}[sd]
    sgn = 1.0 if sd in (0, 1) else -1.0
    lo, hi = (bx0, bx1) if horiz_row else (by0, by1)
    keep = []
    for c in cents:
        lat, var, root_b, outer_b = c[0], c[1], c[2], c[3]
        L = abs(outer_b - root_b)
        tol_in, tol_out = 0.35 * L + 2.0, 0.6 * L + 3.0
        d_root = sgn * (root_b - edge)            # >0：根部在本體外
        if not (-tol_in <= d_root <= tol_out):
            continue
        if sgn * (outer_b - edge) <= 1.0:          # 外端必須在本體外
            continue
        if not (lo - 0.1 * (hi - lo) <= lat <= hi + 0.1 * (hi - lo)):
            continue
        keep.append(c)
    return keep


def refine_pins(bgr: np.ndarray, roi_xyxy, lead_type: str = "gull_wing", pitch_px: float | None = None,
                n_per_side: int | None = None, margin: float = 0.35, contact_frac: float | None = None,
                max_pitch_cv: float = 0.15) -> PinRefineResult:
    import cv2

    H, W = bgr.shape[:2]
    x0, y0, x1, y1 = roi_xyxy
    bw, bh = x1 - x0, y1 - y0
    m = margin * max(bw, bh)
    cx0, cy0 = int(max(0, math.floor(x0 - m))), int(max(0, math.floor(y0 - m)))
    cx1, cy1 = int(min(W, math.ceil(x1 + m))), int(min(H, math.ceil(y1 + m)))
    crop = bgr[cy0:cy1, cx0:cx1]
    res = PinRefineResult(False, [], roi_xyxy=tuple(float(v) for v in roi_xyxy))
    if crop.size == 0 or min(crop.shape[:2]) < 16:
        res.reasons.append("roi_too_small")
        return res
    mask, wt, t = metal_mask(crop)
    res.metal_threshold = t
    size = max(crop.shape[:2])
    comps, _ = _components(mask, min_area=4, max_len=0.45 * size)
    theta = _dominant_angle(comps)
    if theta is None or len(comps) < 2:
        res.reasons.append("no_exposed_leads")
        return res
    res.theta_deg = theta
    # 旋轉到對齊座標系（以裁切中心為軸），擴大畫布避免裁掉角落
    ch, cw = crop.shape[:2]
    c = (cw / 2.0, ch / 2.0)
    R = cv2.getRotationMatrix2D(c, theta, 1.0)
    diag = int(math.ceil(math.hypot(cw, ch)))
    R[0, 2] += (diag - cw) / 2.0
    R[1, 2] += (diag - ch) / 2.0
    wt_r = cv2.warpAffine(wt, R, (diag, diag), flags=cv2.INTER_LINEAR)
    v_full = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)[..., 2].astype(np.float32)
    v_r = cv2.warpAffine(v_full, R, (diag, diag), flags=cv2.INTER_LINEAR, borderValue=255.0)
    bg = v_full[mask == 0] if (mask == 0).sum() > 20 else v_full.ravel()
    sig_w = 1.4826 * max(float(np.median(np.abs(bg - np.median(bg)))), 0.5) / max(255.0 - 0.85 * t, 1.0)
    m_r = (wt_r > 0.05).astype(np.uint8)
    # 去掉對齊後的細長直線（絲印外框、走線）：細核開運算保留、粗核開運算消失者 = 細線
    K, T = max(15, int(0.2 * diag)), 4
    lines = np.zeros_like(m_r)
    for kt, kk in ((np.ones((1, K), np.uint8), np.ones((T, K), np.uint8)), (np.ones((K, 1), np.uint8), np.ones((K, T), np.uint8))):
        thin = cv2.morphologyEx(m_r, cv2.MORPH_OPEN, kt)
        thick = cv2.morphologyEx(m_r, cv2.MORPH_OPEN, kk)
        lines |= thin & (1 - thick)
    lines = cv2.dilate(lines, np.ones((3, 3), np.uint8))
    m_r = m_r & (1 - lines)
    wt_r = wt_r * m_r
    Rinv = cv2.invertAffineTransform(R)
    comps_r, lab_r = _components(m_r, min_area=max(4, int(2e-4 * diag * diag)), max_len=0.45 * diag)
    if not comps_r:
        res.reasons.append("no_exposed_leads")
        return res
    # 中心：ROI 中心轉到旋轉座標
    roi_c = np.array([(x0 + x1) / 2 - cx0, (y0 + y1) / 2 - cy0, 1.0])
    ccx, ccy = R @ roi_c
    frac = contact_frac if contact_frac is not None else CONTACT_FRAC.get(lead_type, 0.5)
    body = _estimate_body(v_r, t, ccx, ccy, (x1 - x0) * (y1 - y0))
    if body is not None:
        # 本體不得明顯超出 ROI（對齊座標系）：暗區連到鄰近元件 / 暗色板面時視為分不出本體
        rc = np.array([[x0, y0, 1], [x1, y0, 1], [x1, y1, 1], [x0, y1, 1]], float) - np.array([cx0, cy0, 0])
        rr = (R @ rc.T).T
        rx0, ry0 = rr.min(0)
        rx1, ry1 = rr.max(0)
        mg = 0.10 * max(rx1 - rx0, ry1 - ry0)
        if body[0] < rx0 - mg or body[1] < ry0 - mg or body[2] > rx1 + mg or body[3] > ry1 + mg:
            body = None
    if body is None:
        res.reasons.append("body_not_separable")
    sides: dict[int, list] = {0: [], 1: [], 2: [], 3: []}
    for cp in comps_r:
        dx, dy = cp["cx"] - ccx, cp["cy"] - ccy
        if cp["L"] > 1.3 * cp["W"]:
            vertical = abs(math.sin(math.radians(cp["major"]))) > 0.707
        else:
            vertical = abs(dy) > abs(dx)
        if vertical:
            sides[1 if dy > 0 else 3].append(cp)
        else:
            sides[0 if dx > 0 else 2].append(cp)
    leads: list[LeadObs] = []
    for sd, cps in sides.items():
        if not cps:
            continue
        horiz_row = sd in (1, 3)          # 引腳沿 y 伸出、沿 x 排列
        outward_pos = sd in (0, 1)        # 右 / 下：座標增加方向朝外
        cents = []                        # (lateral mu, var, root, outer, wsum)
        for cp in cps:
            comp = (lab_r == cp["label"])
            ys, xs = np.nonzero(comp)
            if horiz_row:
                a0, a1, b0, b1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
                sub = (wt_r * comp)[b0:b1, a0:a1]
            else:
                a0, a1, b0, b1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
                sub = (wt_r * comp)[a0:a1, b0:b1].T
            prof = sub.sum(0)
            width = a1 - a0
            # 寬元件（細間距引腳連成一片）：依週期拆分
            windows = [(0, width)]
            per = _pitch_autocorr(prof, pitch_px) if width >= 8 else None
            if per and width > 1.7 * per:
                k_n = max(2, int(round(width / per)))
                start = (width - (k_n - 1) * per) / 2.0
                windows = [(int(round(start + i * per - per / 2)), int(round(start + i * per + per / 2))) for i in range(k_n)]
            for lo, hi in windows:
                lo, hi = max(0, lo), min(width, hi)
                w = prof[lo:hi]
                if hi - lo < 1 or w.sum() <= 0:
                    continue
                xs_ = np.arange(lo, hi)
                mu = float((xs_ * w).sum() / w.sum())
                var = float(((xs_ - mu) ** 2 * w).sum() / w.sum())
                col = sub[:, lo:hi].sum(1)
                cdf = np.cumsum(col) / col.sum()
                q05, q95 = float(np.searchsorted(cdf, 0.05)), float(np.searchsorted(cdf, 0.95)) + 1.0
                root_b, outer_b = (b0 + q05, b0 + q95) if outward_pos else (b0 + q95, b0 + q05)
                cents.append((a0 + mu, var, root_b, outer_b, float(w.sum()), hi - lo))
        if not cents:
            continue
        cents = _filter_side(cents, v_r, horiz_row, outward_pos, t)
        if body is not None:
            cents = _check_body_edge(cents, body, sd, horiz_row)
        # 尺度合理性：引腳必須落在 ROI 沿排方向的範圍內（排除絲印外框角落、板邊反光）
        roi_size = max(bw, bh)
        c_lat = ccx if horiz_row else ccy
        cents = [c for c in cents if abs(c[0] - c_lat) < 0.55 * roi_size]
        if len(cents) >= 2:
            mus_ = sorted(c[0] for c in cents)
            if float(np.median(np.diff(mus_))) > 0.8 * roi_size:
                res.reasons.append(f"{SIDE_NAMES[sd]}:pitch_too_large")
                continue
        if not cents:
            continue
        cents.sort(key=lambda c: c[0])
        mus = np.array([c[0] for c in cents])
        if len(mus) >= 2:
            d = np.diff(mus)
            res.pitch_px[SIDE_NAMES[sd]] = float(np.median(d))
            res.pitch_cv[SIDE_NAMES[sd]] = float(np.std(d) / max(np.mean(d), 1e-9)) if len(d) > 1 else 0.0
        for k, (lat, var, root_b, outer_b, wsum, win) in enumerate(cents):
            con_b = root_b + frac * (outer_b - root_b)
            if horiz_row:
                pts = np.array([[lat, con_b, 1], [lat, outer_b, 1], [lat, root_b, 1]])
                ax = np.array([0.0, 1.0 if outward_pos else -1.0])
            else:
                pts = np.array([[con_b, lat, 1], [outer_b, lat, 1], [root_b, lat, 1]])
                ax = np.array([1.0 if outward_pos else -1.0, 0.0])
            back = (Rinv @ pts.T).T + np.array([cx0, cy0])
            axb = Rinv[:, :2] @ ax
            axb /= np.linalg.norm(axb) + 1e-12
            L = abs(outer_b - root_b)
            leads.append(LeadObs(SIDE_NAMES[sd], k, tuple(back[0]), tuple(back[1]), tuple(back[2]), tuple(axb),
                                 width_px=float(2 * math.sqrt(max(var, 0) * 3)), length_px=float(L),
                                 lateral_std_px=float(sig_w * math.sqrt(max(var, 0.0) * max(win, 1)) / max(wsum, 1e-6) + 0.05),
                                 score=float(min(1.0, wsum / (win * L + 1e-6)))))
    # 單根引腳的邊只在「對邊有 ≥2 根」時保留（SOT 類）；否則多半是反光 / 雜點
    cnt = {s_: sum(1 for l in leads if l.side == s_) for s_ in SIDE_NAMES.values()}
    opp = {"right": "left", "left": "right", "top": "bottom", "bottom": "top"}
    leads = [l for l in leads if cnt[l.side] >= 2 or cnt[opp[l.side]] >= 2]
    for s_ in list(res.pitch_px):
        if not any(l.side == s_ for l in leads):
            res.pitch_px.pop(s_), res.pitch_cv.pop(s_, None)
    res.leads = leads
    if len(leads) < 3:
        res.leads = leads
        res.reasons.append("too_few_leads")
        return res
    if not leads:
        res.reasons.append("no_regular_lead_rows")
        return res
    bad = [s for s, v in res.pitch_cv.items() if v > max_pitch_cv]
    if bad:
        res.reasons.append("irregular_pitch:" + ",".join(bad))
    if n_per_side:
        for s in res.pitch_px:
            got = sum(1 for l in leads if l.side == s)
            if got != n_per_side:
                res.reasons.append(f"{s}:count {got}!={n_per_side}")
    if pitch_px:
        for s, p in res.pitch_px.items():
            if abs(p - pitch_px) / pitch_px > 0.1:
                res.reasons.append(f"{s}:pitch {p:.1f}px vs prior {pitch_px:.1f}px")
    res.ok = not res.reasons
    return res
