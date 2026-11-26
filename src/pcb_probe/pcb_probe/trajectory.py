"""直線接近路徑的時間參數化（純 Python，不依賴 ROS）。

用途：
  * 舊版 moveit_msgs（GetCartesianPath 沒有速度比例欄位）：伺服器以全速參數化並以 TOTG 0.1 s 重新取樣，
    40 mm 只剩約 5 點，相鄰點關節跳變超過驗證上限。改為 1 mm 分段取得密集路徑（moveit_io.cartesian_chunked），
    再由這裡依「針尖線速度 / 線加速度上限」與「關節速度上限 × 比例」產生時間。
  * 新版（伺服器已參數化）：量測針尖最大線速度，超過上限時等比放慢（moveit_io.retime_uniform）。

時間律：沿針尖路徑長度 s 的梯形速度（或三角形）曲線；關節速度 q̇ = dq/ds · ṡ（中央差分）。
"""

import math

import numpy as np


def trapezoid_times(s, v_max, a_max):
    """路徑長度 s（遞增，s[0]=0）→ 各點時間 t 與速率 ṡ。v_max / a_max > 0。"""
    s = np.asarray(s, dtype=float)
    total = float(s[-1])
    if total <= 0:
        return np.zeros(len(s)), np.zeros(len(s))
    t_a = v_max / a_max
    s_a = 0.5 * a_max * t_a ** 2
    v = v_max
    if 2 * s_a >= total:            # 三角形：到不了最高速
        v = math.sqrt(a_max * total)
        t_a = v / a_max
        s_a = total / 2
    t_c = (total - 2 * s_a) / v
    t_total = 2 * t_a + t_c
    t, sd = np.empty(len(s)), np.empty(len(s))
    for i, si in enumerate(s):
        if si <= s_a:
            t[i] = math.sqrt(2 * si / a_max)
            sd[i] = a_max * t[i]
        elif si <= total - s_a:
            t[i] = t_a + (si - s_a) / v
            sd[i] = v
        else:
            rem = max(total - si, 0.0)
            t[i] = t_total - math.sqrt(2 * rem / a_max)
            sd[i] = a_max * (t_total - t[i])
    t[0], t[-1] = 0.0, t_total
    sd[0] = sd[-1] = 0.0
    # 數值保護：時間嚴格遞增
    for i in range(1, len(t)):
        if t[i] <= t[i - 1]:
            t[i] = t[i - 1] + 1e-4
    return t, sd


def time_parameterize_line(qs, tips, v_tcp, a_tcp, joint_vmax=None, vel_scale=1.0):
    """密集關節路徑 qs（N×J）與對應針尖位置 tips（N×3）→ (times, velocities)。

    約束：針尖線速度 ≤ v_tcp、線加速度 ≤ a_tcp；若給 joint_vmax（J,），另外保證 |q̇_j| ≤ vel_scale · vmax_j
    （超過時等比降低 v_tcp、a_tcp 重算）。回傳 times (N,)、velocities (N×J)、資訊 dict。
    """
    q = np.asarray(qs, dtype=float)
    p = np.asarray(tips, dtype=float)
    if len(q) < 2:
        raise ValueError("路徑至少需要 2 點")
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] <= 1e-9:
        raise ValueError("針尖路徑長度為 0")
    # dq/ds：中央差分（端點單側）
    dq_ds = np.gradient(q, s, axis=0) if len(q) > 2 else np.tile((q[1] - q[0]) / s[-1], (2, 1))
    v, a = float(v_tcp), float(a_tcp)
    limited_by = "tcp_speed"
    for _ in range(20):
        t, sd = trapezoid_times(s, v, a)
        qd = dq_ds * sd[:, None]
        if joint_vmax is None:
            break
        lim = vel_scale * np.asarray(joint_vmax, dtype=float)
        ratio = float((np.abs(qd) / lim[None, :]).max())
        if ratio <= 1.0 + 1e-9:
            break
        v /= ratio * 1.02
        a /= (ratio * 1.02) ** 2
        limited_by = "joint_velocity"
    qd[0] = 0.0
    qd[-1] = 0.0
    info = {"path_length_m": float(s[-1]), "duration_s": float(t[-1]), "peak_tcp_speed_mps": float(sd.max()),
            "tcp_speed_limit_mps": float(v_tcp), "applied_tcp_speed_mps": v, "limited_by": limited_by}
    return t, qd, info


def max_tcp_speed(times, tips):
    """軌跡點之間的針尖平均線速度最大值（m/s）。"""
    t = np.asarray(times, dtype=float)
    p = np.asarray(tips, dtype=float)
    if len(t) < 2:
        return 0.0
    dt = np.diff(t)
    d = np.linalg.norm(np.diff(p, axis=0), axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        v = np.where(dt > 0, d / dt, 0.0)
    return float(v.max())
