"""離線可達性分析（不需要 MoveIt / ROS 執行中）：官方 URDF + 數值 IK，檢查每個焊盤的停止 / 預接近位姿。

用途：dry-run 前快速檢查「探針工具長度、安裝方向、PCB 位姿」下哪些焊盤在工作空間內、關節裕度與
可操作度（Jacobian 最小奇異值）。**不做碰撞檢查**（碰撞、直線路徑、轉移規劃由 MoveIt 在 dry-run / sim 中驗證）。

IK：阻尼最小平方（DLS），解析幾何 Jacobian，關節限位夾限，多個固定種子（可重現）。
"""

import math
import os

import numpy as np

from . import geometry as g
from .config import stop_offset


def find_description_urdf(profile, workspace=None):
    """機型設定 description.{package, urdf} → 檔案路徑（先找 ament 安裝目錄，再找原始碼 src/agx_arm_ros）。"""
    d = profile.description
    if not d.get("urdf"):
        raise FileNotFoundError(f"機型設定 {profile.path} 沒有 description.urdf")
    cands = []
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory(d["package"]), d["urdf"]))
    except Exception:  # noqa: BLE001
        pass
    ws = workspace or os.environ.get("PIPER_WS") or os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    for root, dirs, _ in os.walk(os.path.join(ws, "src")):
        if os.path.basename(root) == d["package"]:
            cands.append(os.path.join(root, d["urdf"]))
            dirs[:] = []
        if root.count(os.sep) - ws.count(os.sep) > 4:
            dirs[:] = []
    for c in cands:
        if os.path.isfile(c):
            return c
    raise FileNotFoundError(f"找不到 {d['package']}/{d['urdf']}（先 scripts/setup_sources.sh 取得官方原始碼）")


class ChainKinematics:
    """UrdfChain 的 FK + 幾何 Jacobian + DLS IK。"""

    def __init__(self, chain, joint_names):
        self.chain = chain
        self.names = list(joint_names)
        self.lo = np.array([chain.limits.get(n, (-math.pi, math.pi))[0] for n in self.names])
        self.hi = np.array([chain.limits.get(n, (-math.pi, math.pi))[1] for n in self.names])

    def fk(self, q):
        return self.chain.fk(dict(zip(self.names, q)))

    def jacobian(self, q):
        qd = dict(zip(self.names, q))
        t = np.eye(4)
        axes, origins = [], []
        for j in self.chain.chain:
            t = t @ j["origin"]
            if j["type"] in ("revolute", "continuous"):
                axes.append(t[:3, :3] @ np.asarray(j["axis"], dtype=float))
                origins.append(t[:3, 3].copy())
                t = t @ g.make_tf(g.axis_angle(j["axis"], qd[j["name"]]))
        pe = t[:3, 3]
        jac = np.zeros((6, len(axes)))
        for i, (z, o) in enumerate(zip(axes, origins)):
            jac[:3, i] = np.cross(z, pe - o)
            jac[3:, i] = z
        return jac, t

    @staticmethod
    def _err(t, target):
        dp = target[:3, 3] - t[:3, 3]
        r = target[:3, :3] @ t[:3, :3].T
        ang = g.rotation_error(np.eye(3), r)
        if ang < 1e-12:
            w = np.zeros(3)
        else:
            w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
            s = np.linalg.norm(w)
            w = w / s * ang if s > 1e-12 else np.zeros(3)
        return np.concatenate([dp, w])

    def ik(self, target, seeds, pos_tol=1e-5, rot_tol=1e-4, iters=300, damping=0.02):
        """回傳 (q 或 None, 資訊)。種子依序嘗試。"""
        best = None
        for seed in seeds:
            q = np.clip(np.asarray(seed, dtype=float), self.lo, self.hi)
            for _ in range(iters):
                jac, t = self.jacobian(q)
                e = self._err(t, target)
                if np.linalg.norm(e[:3]) < pos_tol and np.linalg.norm(e[3:]) < rot_tol:
                    return q, {"pos_err_m": float(np.linalg.norm(e[:3])), "rot_err_rad": float(np.linalg.norm(e[3:]))}
                lam2 = damping ** 2
                dq = jac.T @ np.linalg.solve(jac @ jac.T + lam2 * np.eye(6), e)
                n = np.abs(dq).max()
                if n > 0.3:
                    dq *= 0.3 / n
                q = np.clip(q + dq, self.lo, self.hi)
            e = self._err(self.fk(q), target)
            cand = (float(np.linalg.norm(e[:3])), q)
            if best is None or cand[0] < best[0]:
                best = cand
        return None, {"pos_err_m": best[0] if best else None}

    def margins(self, q):
        """距關節限位的最小裕度（rad）與 Jacobian 最小奇異值。"""
        m = float(np.min(np.minimum(q - self.lo, self.hi - q)))
        jac, _ = self.jacobian(q)
        return m, float(np.linalg.svd(jac, compute_uv=False)[-1])


def seeds_for(kin, home, n_random=6, seed=0):
    rng = np.random.default_rng(seed)
    out = [np.asarray(home, dtype=float), np.array([0.0, 1.0, -1.0, 0.0, 0.5, 0.0])]
    for _ in range(n_random):
        out.append(rng.uniform(kin.lo, kin.hi))
    return out


def analyze(scene, tool, profile, task_cfg, urdf_xml, points=None, yaw_deg=None):
    """每個測點：各 yaw 的停止 / 預接近位姿 IK（法蘭目標 = 針尖目標 · inv(T_flange_tip)）。"""
    chain = g.UrdfChain(urdf_xml, profile.base_frame, profile.flange_link)
    kin = ChainKinematics(chain, profile.joint_names)
    home = profile.description.get("home_joints") or [0.0] * len(profile.joint_names)
    seeds = seeds_for(kin, home)
    gap = stop_offset(task_cfg)
    dist = float(task_cfg["approach"]["approach_distance"])
    yaws = yaw_deg if yaw_deg is not None else [float(y) for y in task_cfg.get("yaw_candidates_deg", [0, 90, 180, 270])]
    t_tip_flange = g.inv_tf(tool.t_flange_tip)
    out = []
    for name in points or list(scene.test_points):
        tp = scene.test_points[name]
        best = None
        tried = []
        for yaw in yaws:
            tg = g.probe_targets(scene.t_base_pcb, tp.xyz, tp.normal, math.radians(yaw), gap, dist)
            q_stop, i1 = kin.ik(tg["stop"] @ t_tip_flange, seeds)
            if q_stop is None:
                tried.append({"yaw_deg": yaw, "stop": False})
                continue
            q_hover, i2 = kin.ik(tg["hover"] @ t_tip_flange, [q_stop] + seeds)
            if q_hover is None:
                tried.append({"yaw_deg": yaw, "stop": True, "hover": False})
                continue
            m1, s1 = kin.margins(q_stop)
            m2, s2 = kin.margins(q_hover)
            cand = {"yaw_deg": yaw, "q_stop": [round(float(v), 5) for v in q_stop],
                    "joint_margin_rad": round(min(m1, m2), 4), "min_singular_value": round(min(s1, s2), 5),
                    "flange_height_m": round(float((tg["stop"] @ t_tip_flange)[2, 3]), 5)}
            tried.append({"yaw_deg": yaw, "stop": True, "hover": True})
            if best is None or cand["joint_margin_rad"] > best["joint_margin_rad"]:
                best = cand
        p_base = (scene.t_base_pcb @ np.append(np.asarray(tp.xyz, dtype=float), 1.0))[:3]
        out.append({"point": name, "net": tp.meta.get("net", tp.note), "reachable": best is not None,
                    "base_xyz_m": [round(float(v), 5) for v in p_base],
                    "distance_from_base_m": round(float(np.linalg.norm(p_base)), 4),
                    "best": best, "yaws_tried": len(tried),
                    "yaws_reachable": sum(1 for t in tried if t.get("hover"))})
    return out
