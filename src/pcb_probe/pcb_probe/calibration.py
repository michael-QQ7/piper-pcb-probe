"""PCB ↔ 機械臂基座標定、TCP（針尖）標定（純 Python + numpy，不依賴 ROS）。

座標轉換鏈（本專案慣例 T_a_b = b 在 a 中的位姿，p_a = T_a_b · p_b）：

    PCB 座標系 ──T_base_pcb──► 機械臂基座 base ──T_base_flange(q)──► 法蘭 flange（link6）──T_flange_tip──► 探針 TCP
                 （本模組標定）                     （正運動學）                              （tools/*.yaml，或樞軸標定）

  針尖目標 T_base_tip = T_base_pcb · T_pcb_tip；法蘭目標 T_base_flange = T_base_tip · inv(T_flange_tip)。
  雙臂預留：world ──T_world_base_i──► base_i（目前單臂，world = base）。

標定方法：
  manual      直接給 xyz + rpy（量測或圖面值）
  fiducial    ≥3 個非共線基準點：pcb 座標（KiCad 基準點 / 測點）↔ base 座標（探針觸碰或視覺量得）
              → 剛體最小平方（Kabsch，無縮放），回報每點殘差、RMS、最大值與條件數
  planar      板子水平（板面法線 = base +z）時的 2D 擬合（x, y, yaw），z 取量測平均；至少 2 點
  pivot       TCP 樞軸標定：針尖固定在同一點、法蘭取多個姿態 → 解 T_flange_tip 的平移與樞軸點

量測來源（FiducialSource）：ManualFiducials（YAML / dict）、ProbeTouchFiducials（觸碰時的 FK，預留真機流程）、
VisionFiducials（**預留介面，未實作**）。
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np
import yaml

from . import geometry as g


class CalibrationError(ValueError):
    """標定資料不足、退化（共線）或殘差超限。"""


# ---------------------------------------------------------------- 擬合
def fit_rigid_transform(src, dst, weights=None):
    """求 T 使 dst ≈ T · src（剛體，無縮放）。src：pcb 座標點 (N,3)；dst：base 座標點 (N,3)。

    回傳 (T 4x4, info)。info：residuals_m（每點）、rms_m、max_m、singular_values、condition。
    """
    p = np.asarray(src, dtype=float)
    q = np.asarray(dst, dtype=float)
    if p.shape != q.shape or p.ndim != 2 or p.shape[1] != 3:
        raise CalibrationError(f"點集形狀不符：src {p.shape}、dst {q.shape}")
    n = len(p)
    if n < 3:
        raise CalibrationError(f"剛體標定至少需要 3 個點，實際 {n}")
    w = np.ones(n) if weights is None else np.asarray(weights, dtype=float)
    w = w / w.sum()
    pc = (w[:, None] * p).sum(0)
    qc = (w[:, None] * q).sum(0)
    p0, q0 = p - pc, q - qc
    sv_src = np.linalg.svd(p0, compute_uv=False)
    span = sv_src[0] if sv_src[0] > 0 else 1.0
    if sv_src[1] / span < 1e-3:
        raise CalibrationError(f"基準點近乎共線（奇異值 {sv_src.round(6).tolist()}），無法決定繞連線的旋轉；請用非共線的 3 點以上")
    h = (w[:, None] * p0).T @ q0
    u, s, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    t = qc - r @ pc
    tf = g.make_tf(r, t)
    res = np.linalg.norm((p @ r.T + t) - q, axis=1)
    info = {"points": n, "residuals_m": res.tolist(), "rms_m": float(math.sqrt((res ** 2).mean())),
            "max_m": float(res.max()), "singular_values_src": sv_src.tolist(),
            "condition": float(sv_src[0] / max(sv_src[1], 1e-15))}
    return tf, info


def fit_planar_transform(src_xy, dst_xyz, z=None):
    """板面與 base xy 平面平行時的 2D 擬合（x, y, yaw）；z 取 dst 平均或指定值。至少 2 點。"""
    p = np.asarray(src_xy, dtype=float)[:, :2]
    q = np.asarray(dst_xyz, dtype=float)
    if len(p) < 2 or len(p) != len(q):
        raise CalibrationError("平面標定至少需要 2 個點，且兩組點數相同")
    pc, qc = p.mean(0), q[:, :2].mean(0)
    p0, q0 = p - pc, q[:, :2] - qc
    if np.linalg.norm(p0, axis=1).max() < 1e-6:
        raise CalibrationError("平面標定的點重合")
    yaw = math.atan2((p0[:, 0] * q0[:, 1] - p0[:, 1] * q0[:, 0]).sum(), (p0 * q0).sum())
    c, s = math.cos(yaw), math.sin(yaw)
    r2 = np.array([[c, -s], [s, c]])
    t2 = qc - r2 @ pc
    zz = float(q[:, 2].mean()) if z is None else float(z)
    tf = g.make_tf(g.rpy_to_matrix(0.0, 0.0, yaw), [t2[0], t2[1], zz])
    pts3 = np.column_stack([p, np.zeros(len(p))])
    res = np.linalg.norm((pts3 @ tf[:3, :3].T + tf[:3, 3]) - q, axis=1)
    return tf, {"points": len(p), "residuals_m": res.tolist(), "rms_m": float(math.sqrt((res ** 2).mean())),
                "max_m": float(res.max()), "z_spread_m": float(q[:, 2].max() - q[:, 2].min()), "yaw_rad": yaw}


def pivot_calibration(t_base_flange_list):
    """TCP 樞軸標定：針尖抵住同一固定點、以 ≥4 個不同姿態記錄 T_base_flange（FK）。

    解 R_i · t + p_i = P（t：針尖在法蘭座標系，P：樞軸點在 base）。回傳 (t, P, info)。
    只求平移；工具軸方向由安裝設計決定（tools/*.yaml 的 rpy）。
    """
    tfs = [np.asarray(t, dtype=float) for t in t_base_flange_list]
    if len(tfs) < 4:
        raise CalibrationError(f"樞軸標定至少需要 4 個姿態，實際 {len(tfs)}")
    a = np.vstack([np.hstack([t[:3, :3], -np.eye(3)]) for t in tfs])
    b = np.concatenate([-t[:3, 3] for t in tfs])
    sv = np.linalg.svd(a, compute_uv=False)
    if sv[-1] / sv[0] < 1e-4:
        raise CalibrationError("姿態變化不足（旋轉軸太接近），樞軸標定無法收斂；請加大各姿態的傾角差")
    x, *_ = np.linalg.lstsq(a, b, rcond=None)
    t, pv = x[:3], x[3:]
    res = np.array([np.linalg.norm(tt[:3, :3] @ t + tt[:3, 3] - pv) for tt in tfs])
    return t, pv, {"poses": len(tfs), "residuals_m": res.tolist(), "rms_m": float(math.sqrt((res ** 2).mean())),
                   "max_m": float(res.max()), "condition": float(sv[0] / sv[-1])}


# ---------------------------------------------------------------- 量測來源
class FiducialSource:
    """基準點量測來源：回傳 {名稱: base 座標 [x, y, z] (m)}。"""
    kind = "abstract"

    def measure(self, names):
        raise NotImplementedError


class ManualFiducials(FiducialSource):
    """人工輸入 / 外部量測結果（YAML：measured: {FID1: [x, y, z], ...}，單位 m）。"""
    kind = "manual"

    def __init__(self, measured):
        self.data = {k: [float(v) for v in xyz] for k, xyz in (measured or {}).items()}

    def measure(self, names):
        missing = [n for n in names if n not in self.data]
        if missing:
            raise CalibrationError(f"缺少基準點量測值：{missing}")
        return {n: self.data[n] for n in names}


class ProbeTouchFiducials(FiducialSource):
    """探針觸碰標定（預留真機流程）：操作員以低速把針尖對準基準點後，記錄該時刻關節角，
    由 tip_fk(q) → T_base_tip 求針尖位置。虛擬環境可用任意 FK 函式測試。"""
    kind = "probe_touch"

    def __init__(self, tip_fk, recorded_joints):
        self.tip_fk = tip_fk
        self.recorded = dict(recorded_joints)

    def measure(self, names):
        missing = [n for n in names if n not in self.recorded]
        if missing:
            raise CalibrationError(f"尚未記錄觸碰姿態：{missing}")
        return {n: self.tip_fk(self.recorded[n])[:3, 3].tolist() for n in names}


class VisionFiducials(FiducialSource):
    """視覺定位（預留）：相機內外參 + 基準點影像偵測 → base 座標。本階段未實作。"""
    kind = "vision"

    def __init__(self, camera=None, detector=None):
        self.camera, self.detector = camera, detector

    def measure(self, names):
        raise NotImplementedError("視覺基準點定位尚未實作（預留介面：camera.intrinsics / T_base_camera / detector.detect）")


# ---------------------------------------------------------------- 標定結果
@dataclass
class Calibration:
    name: str
    method: str                       # manual | fiducial | planar
    t_base_pcb: np.ndarray
    quality: dict = field(default_factory=dict)
    points: list = field(default_factory=list)   # [{name, pcb_m, base_m, residual_m}]
    created: str = ""
    notes: str = ""
    source: str = ""                  # 量測來源 kind
    synthetic: bool = False           # True = 演示 / 測試用的合成資料，不是實際量測

    def xyz_rpy(self):
        return [float(v) for v in self.t_base_pcb[:3, 3]], list(matrix_to_rpy(self.t_base_pcb[:3, :3]))

    def to_dict(self):
        xyz, rpy = self.xyz_rpy()
        return {
            "name": self.name, "method": self.method, "source": self.source, "synthetic": self.synthetic,
            "created": self.created, "notes": self.notes,
            "t_base_pcb": {"xyz": [round(v, 9) for v in xyz], "rpy": [round(v, 9) for v in rpy],
                           "matrix": [[round(float(v), 12) for v in row] for row in self.t_base_pcb]},
            "quality": self.quality, "points": self.points,
        }

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            f.write("# PCB ↔ 機械臂基座標定結果（pcb_probe.calibration 產生）。T_base_pcb：pcb 座標系在 base 中的位姿，m / rad。\n")
            if self.synthetic:
                f.write("# ⚠ synthetic: true —— 演示用合成資料（由名義位姿加雜訊產生），不是實際量測結果。\n")
            yaml.safe_dump(self.to_dict(), f, allow_unicode=True, sort_keys=False)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            d = yaml.safe_load(f) or {}
        tb = d.get("t_base_pcb") or {}
        if "matrix" in tb:
            t = np.asarray(tb["matrix"], dtype=float)
        elif "xyz" in tb:
            t = g.tf_from_xyz_rpy(tb["xyz"], tb.get("rpy", [0, 0, 0]))
        else:
            raise CalibrationError(f"{path}: 缺少 t_base_pcb")
        if t.shape != (4, 4) or abs(np.linalg.det(t[:3, :3]) - 1.0) > 1e-6:
            raise CalibrationError(f"{path}: t_base_pcb 不是有效的剛體變換")
        return cls(name=d.get("name", ""), method=d.get("method", ""), t_base_pcb=t, quality=d.get("quality", {}),
                   points=d.get("points", []), created=d.get("created", ""), notes=d.get("notes", ""),
                   source=d.get("source", ""), synthetic=bool(d.get("synthetic", False)))


def matrix_to_rpy(r):
    """旋轉矩陣 → URDF RPY（R = Rz(y) Ry(p) Rx(r)）。"""
    r = np.asarray(r, dtype=float)
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # 萬向鎖
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return roll, pitch, yaw


def calibrate_fiducials(name, pcb_points, source, method="fiducial", max_rms=0.0005, max_residual=0.001,
                        notes="", synthetic=False):
    """pcb_points：{名稱: pcb 座標 [x, y, z] (m)}；source：FiducialSource。殘差超限 → CalibrationError。"""
    names = sorted(pcb_points)
    measured = source.measure(names)
    src = [pcb_points[n] for n in names]
    dst = [measured[n] for n in names]
    if method == "fiducial":
        tf, info = fit_rigid_transform(src, dst)
    elif method == "planar":
        tf, info = fit_planar_transform(src, dst)
    else:
        raise CalibrationError(f"未知的標定方法 {method}")
    pts = [{"name": n, "pcb_m": [float(v) for v in src[i]], "base_m": [float(v) for v in dst[i]],
            "residual_m": float(info["residuals_m"][i])} for i, n in enumerate(names)]
    quality = {k: v for k, v in info.items() if k != "residuals_m"}
    quality.update({"max_rms_allowed_m": max_rms, "max_residual_allowed_m": max_residual})
    cal = Calibration(name=name, method=method, t_base_pcb=tf, quality=quality, points=pts,
                      created=time.strftime("%Y-%m-%dT%H:%M:%S%z"), notes=notes, source=source.kind,
                      synthetic=synthetic)
    if info["rms_m"] > max_rms or info["max_m"] > max_residual:
        raise CalibrationError(f"標定殘差超限：RMS {info['rms_m'] * 1e3:.3f} mm（上限 {max_rms * 1e3:.3f}），"
                               f"最大 {info['max_m'] * 1e3:.3f} mm（上限 {max_residual * 1e3:.3f}）；"
                               f"請檢查基準點對應或量測", cal)
    return cal


# ---------------------------------------------------------------- 座標轉換鏈
@dataclass
class FrameChain:
    """PCB → Base → Flange → TCP。t_world_base 為雙臂預留（單臂 = 單位矩陣）。"""
    t_base_pcb: np.ndarray
    t_flange_tip: np.ndarray
    t_world_base: np.ndarray = field(default_factory=lambda: np.eye(4))

    def point_in_base(self, p_pcb):
        return (self.t_base_pcb @ np.append(np.asarray(p_pcb, dtype=float), 1.0))[:3]

    def normal_in_base(self, n_pcb):
        n = self.t_base_pcb[:3, :3] @ np.asarray(n_pcb, dtype=float)
        return n / np.linalg.norm(n)

    def flange_for_tip(self, t_base_tip):
        """針尖目標 → 法蘭目標（base）。"""
        return t_base_tip @ g.inv_tf(self.t_flange_tip)

    def tip_for_flange(self, t_base_flange):
        return t_base_flange @ self.t_flange_tip

    def in_world(self, t_base_x):
        return self.t_world_base @ t_base_x

    def describe(self):
        def xr(t):
            return {"xyz": [round(float(v), 6) for v in t[:3, 3]],
                    "rpy": [round(v, 6) for v in matrix_to_rpy(t[:3, :3])]}
        return {"world_T_base": xr(self.t_world_base), "base_T_pcb": xr(self.t_base_pcb),
                "flange_T_tcp": xr(self.t_flange_tip)}
