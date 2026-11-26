"""KiCad / 場景名義座標 ↔ 視覺觀測的配對與修正估計（純 numpy，無 ROS）。

流程：
  1. 可用候選（usable_for_probe 或至少 refine_ok + 已標定）以 H⁻¹ 映到 pcb 平面；
  2. 每個名義目標在閘門 gate_m 內找最近候選（一對一，貪婪依距離）；
  3. 以所有配對做 RANSAC 2D 剛體（或相似）擬合 → 全域修正（等效 T_base_pcb 的平面誤差）；
  4. 每個目標：觀測 − 名義 = delta；扣掉全域修正後的殘差 > tol_m → rejected（可能配錯 / 局部變形 / 誤檢）。
任務層可以選：只用全域修正更新 T_base_pcb，或對 accepted 目標用逐點觀測值。
"""

from __future__ import annotations

import math

import numpy as np

from .calib import img_to_pcb
from .interface import Calibration, ContactCandidate, TargetCorrection


def fit_rigid2d(src: np.ndarray, dst: np.ndarray, with_scale: bool = False) -> tuple[np.ndarray, float, np.ndarray]:
    """最小平方 dst ≈ s·R·src + t（Umeyama）。回傳 (R, s, t)。"""
    ms, md = src.mean(0), dst.mean(0)
    A, B = src - ms, dst - md
    U, S, Vt = np.linalg.svd(B.T @ A)
    D = np.diag([1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = float((S * np.diag(D)).sum() / max((A ** 2).sum(), 1e-18)) if with_scale else 1.0
    t = md - s * R @ ms
    return R, s, t


def ransac_rigid2d(src, dst, tol: float, iters: int = 200, with_scale: bool = False, seed: int = 0):
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    n = len(src)
    if n < 2:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters if n > 2 else 1):
        idx = rng.choice(n, 2, replace=False) if n > 2 else np.arange(2)
        R, s, t = fit_rigid2d(src[idx], dst[idx], with_scale)
        err = np.linalg.norm((s * (R @ src.T)).T + t - dst, axis=1)
        inl = err < tol
        if best is None or inl.sum() > best[0].sum() or (inl.sum() == best[0].sum() and err[inl].mean() < best[1]):
            best = (inl, float(err[inl].mean()) if inl.any() else 1e9)
    inl = best[0]
    R, s, t = fit_rigid2d(src[inl], dst[inl], with_scale)
    err = np.linalg.norm((s * (R @ src.T)).T + t - dst, axis=1)
    return {"R": R, "s": s, "t": t, "inliers": inl, "err": err,
            "theta_rad": float(math.atan2(R[1, 0], R[0, 0])), "rmse": float(np.sqrt(np.mean(err[inl] ** 2)))}


def estimate_corrections(nominal: dict[str, tuple[float, float]], contacts: list[ContactCandidate], calib: Calibration,
                         gate_m: float = 0.6e-3, tol_m: float = 0.1e-3, kinds: tuple[str, ...] = ("lead", "pad", "test_point"),
                         with_scale: bool = False, require_usable: bool = True) -> tuple[list[TargetCorrection], dict | None]:
    if calib.status != "calibrated" or not calib.H_img_from_pcb:
        return [TargetCorrection(k, list(v), None, None, None, None, None, "no_observation", ["uncalibrated"])
                for k, v in nominal.items()], None
    H = np.asarray(calib.H_img_from_pcb)
    cands = [c for c in contacts if c.kind in kinds and (c.usable_for_probe if require_usable else c.refine_ok)]
    if cands:
        P = img_to_pcb(H, [c.image_xy for c in cands])
        for c, p in zip(cands, P):
            c.pcb_xy_m = [float(p[0]), float(p[1])]
    names = list(nominal)
    N = np.array([nominal[k] for k in names], float).reshape(-1, 2)
    pairs = []
    if cands:
        O = np.array([c.pcb_xy_m for c in cands])
        D = np.linalg.norm(N[:, None, :] - O[None, :, :], axis=2)
        used_n, used_o = set(), set()
        for flat in np.argsort(D, axis=None):
            i, j = divmod(int(flat), D.shape[1])
            if D[i, j] > gate_m:
                break
            if i in used_n or j in used_o:
                continue
            used_n.add(i), used_o.add(j)
            pairs.append((i, j))
    glob = None
    if len(pairs) >= 2:
        src = np.array([N[i] for i, _ in pairs])
        dst = np.array([cands[j].pcb_xy_m for _, j in pairs])
        r = ransac_rigid2d(src, dst, tol=tol_m, with_scale=with_scale)
        glob = {"model": "similarity2d" if with_scale else "rigid2d", "tx_m": float(r["t"][0]), "ty_m": float(r["t"][1]),
                "theta_rad": r["theta_rad"], "scale": r["s"], "inliers": int(r["inliers"].sum()), "pairs": len(pairs),
                "rmse_m": r["rmse"]}
    out = []
    pmap = {i: j for i, j in pairs}
    for i, k in enumerate(names):
        if i not in pmap:
            out.append(TargetCorrection(k, list(N[i]), None, None, None, None, None, "no_observation", ["no_candidate_in_gate"]))
            continue
        c = cands[pmap[i]]
        o = np.array(c.pcb_xy_m)
        sigma = c.image_std_px * (calib.m_per_px or 0.0)
        resid = None
        reasons = []
        if glob:
            R = np.array([[math.cos(glob["theta_rad"]), -math.sin(glob["theta_rad"])],
                          [math.sin(glob["theta_rad"]), math.cos(glob["theta_rad"])]])
            pred = glob["scale"] * R @ N[i] + np.array([glob["tx_m"], glob["ty_m"]])
            resid = float(np.linalg.norm(o - pred))
            if resid > tol_m:
                reasons.append(f"residual {resid * 1e6:.0f}um > {tol_m * 1e6:.0f}um")
        else:
            reasons.append("single_pair_no_global_check")
        out.append(TargetCorrection(k, list(N[i]), list(o), list(o - N[i]), resid, sigma, c.id,
                                    "accepted" if not reasons else "rejected", reasons))
    return out, glob
