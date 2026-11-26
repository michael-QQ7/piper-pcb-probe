"""影像 ↔ PCB 平面標定（單應矩陣）與視差誤差估算。

板面是平面：pcb (x, y, 0) → 影像 (u, v) 是一個 3×3 單應。用 ≥4 個已知 pcb 座標的點（fiducial、測試點、
棋盤格）以 RANSAC 求解；報告重投影 RMSE。

⚠ 單應只對 z = 0（板面）成立。引腳肩部 / 元件頂面高於板面 h 時，非正射相機會產生視差：
  誤差 ≈ h · tan(視線與板面法線夾角)。例如 h = 1 mm、偏軸 10° → 0.18 mm，已超過 0.5 mm pitch 的 1/3。
  建議：相機盡量正對板面（或用遠心鏡頭），量測點取腳掌 / 焊盤（≈ 板面高度），並在任務層加 h 補償。
"""

from __future__ import annotations

import math

import numpy as np

from .interface import Calibration


def homography_from_points(pcb_xy_m, img_xy_px, ransac_px: float = 2.0) -> tuple[np.ndarray, dict]:
    import cv2

    P = np.asarray(pcb_xy_m, np.float64).reshape(-1, 2)
    I = np.asarray(img_xy_px, np.float64).reshape(-1, 2)
    if len(P) < 4:
        raise ValueError("單應標定至少需要 4 個點")
    H, inl = cv2.findHomography(P, I, cv2.RANSAC, ransac_px)
    if H is None:
        raise RuntimeError("單應求解失敗")
    inl = inl.ravel().astype(bool)
    err = np.linalg.norm(pcb_to_img(H, P) - I, axis=1)
    return H, {"rmse_px": float(np.sqrt(np.mean(err[inl] ** 2))), "inliers": int(inl.sum()), "n": len(P),
               "max_err_px": float(err[inl].max())}


def pcb_to_img(H, pts_m) -> np.ndarray:
    p = np.c_[np.asarray(pts_m, float).reshape(-1, 2), np.ones(len(np.asarray(pts_m).reshape(-1, 2)))] @ np.asarray(H).T
    return p[:, :2] / p[:, 2:3]


def img_to_pcb(H, pts_px) -> np.ndarray:
    return pcb_to_img(np.linalg.inv(np.asarray(H)), pts_px)


def local_m_per_px(H, pcb_xy_m=(0.05, 0.04)) -> float:
    """在 pcb 點附近的平均比例（m/px），由單應的局部雅可比求得。"""
    p0 = np.asarray(pcb_xy_m, float)
    d = 1e-4
    a = pcb_to_img(H, [p0, p0 + [d, 0], p0 + [0, d]])
    sx = np.linalg.norm(a[1] - a[0]) / d
    sy = np.linalg.norm(a[2] - a[0]) / d
    return 2.0 / (sx + sy)


def calibration_from_points(pcb_xy_m, img_xy_px, method: str = "fiducials", max_rmse_px: float = 1.0,
                            center_m=(0.05, 0.04)) -> Calibration:
    H, st = homography_from_points(pcb_xy_m, img_xy_px)
    ok = st["rmse_px"] <= max_rmse_px and st["inliers"] >= 4
    return Calibration(status="calibrated" if ok else "uncalibrated", H_img_from_pcb=np.asarray(H).tolist(),
                       rmse_px=st["rmse_px"], m_per_px=local_m_per_px(H, center_m), method=method,
                       note="" if ok else f"rmse {st['rmse_px']:.2f}px > {max_rmse_px}px 或內點不足")


def parallax_error_m(height_m: float, offaxis_deg: float) -> float:
    return height_m * math.tan(math.radians(offaxis_deg))
