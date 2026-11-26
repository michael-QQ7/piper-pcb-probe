"""純幾何工具（不依賴 ROS，可直接 pytest）。

慣例：
  * 4x4 齊次矩陣 T_a_b 表示「b 座標系在 a 座標系中的位姿」，p_a = T_a_b @ p_b。
  * 四元數順序 (x, y, z, w)，與 geometry_msgs 一致。
  * RPY 為 URDF 慣例（固定軸 X-Y-Z，R = Rz(yaw) Ry(pitch) Rx(roll)）。
  * 探針工具座標系：z 軸沿探針軸線、由法蘭指向針尖；接近測點時 z_tool = -n（n 為板面外法線）。
"""

import math
import xml.etree.ElementTree as ET

import numpy as np


# ---------------------------------------------------------------- 基本變換
def rpy_to_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_angle(axis, angle):
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def make_tf(rot=None, trans=None):
    t = np.eye(4)
    if rot is not None:
        t[:3, :3] = rot
    if trans is not None:
        t[:3, 3] = np.asarray(trans, dtype=float)
    return t


def tf_from_xyz_rpy(xyz, rpy=(0.0, 0.0, 0.0)):
    return make_tf(rpy_to_matrix(*rpy), xyz)


def inv_tf(t):
    r = t[:3, :3]
    out = np.eye(4)
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t[:3, 3]
    return out


def quat_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(r):
    """旋轉矩陣 → (x, y, z, w)，w >= 0。"""
    m = np.asarray(r, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def rotation_error(r1, r2):
    """兩旋轉之間的夾角 (rad)。用 atan2 形式，小角度時不受 acos 的數值解析度限制。"""
    r = np.asarray(r1).T @ np.asarray(r2)
    c = (np.trace(r) - 1.0) / 2.0
    s = 0.5 * math.sqrt((r[2, 1] - r[1, 2]) ** 2 + (r[0, 2] - r[2, 0]) ** 2 + (r[1, 0] - r[0, 1]) ** 2)
    return math.atan2(s, c)


def tf_error(t1, t2):
    """(位置誤差 m, 姿態誤差 rad)。"""
    return float(np.linalg.norm(t1[:3, 3] - t2[:3, 3])), rotation_error(t1[:3, :3], t2[:3, :3])


# ---------------------------------------------------------------- 探針位姿
def tool_orientation(normal, ref_x, yaw):
    """探針姿態：z_tool = -normal（針尖朝向板面），x_tool = ref_x 投影到垂直面後繞 z_tool 旋轉 yaw。

    探針為軸對稱，yaw 是可自由選擇的冗餘自由度（用來找可達 / 無碰撞的解）。
    """
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    z = -n
    rx = np.asarray(ref_x, dtype=float)
    x0 = rx - np.dot(rx, z) * z
    if np.linalg.norm(x0) < 1e-6:  # ref_x 與法線平行：任取垂直方向
        cand = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        x0 = cand - np.dot(cand, z) * z
    x0 = x0 / np.linalg.norm(x0)
    x = math.cos(yaw) * x0 + math.sin(yaw) * np.cross(z, x0)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def probe_targets(t_base_pcb, point_pcb, normal_pcb, yaw, standoff_gap, approach_distance):
    """依測點計算針尖目標位姿（base 座標系）。

    回傳 dict：
      surface  板面測點 (3,)
      normal   板面外法線 (3,)，base 座標系
      stop     針尖停止位姿 4x4（測點沿法線外移 standoff_gap）
      hover    預接近位姿 4x4（再外移 approach_distance）
    """
    r = t_base_pcb[:3, :3]
    p = r @ np.asarray(point_pcb, dtype=float) + t_base_pcb[:3, 3]
    n = r @ np.asarray(normal_pcb, dtype=float)
    n = n / np.linalg.norm(n)
    rot = tool_orientation(n, r[:, 0], yaw)
    stop = make_tf(rot, p + n * standoff_gap)
    hover = make_tf(rot, p + n * (standoff_gap + approach_distance))
    return {"surface": p, "normal": n, "stop": stop, "hover": hover}


def point_line_distance(p, a, b):
    """點 p 到線段 a→b 所在直線的距離。"""
    p, a, b = (np.asarray(v, dtype=float) for v in (p, a, b))
    d = b - a
    nd = np.linalg.norm(d)
    if nd < 1e-12:
        return float(np.linalg.norm(p - a))
    return float(np.linalg.norm(np.cross(d, a - p)) / nd)


def progress_along(p, a, b):
    """p 在 a→b 上的投影比例（0 = a，1 = b）。"""
    p, a, b = (np.asarray(v, dtype=float) for v in (p, a, b))
    d = b - a
    return float(np.dot(p - a, d) / max(np.dot(d, d), 1e-24))


# ---------------------------------------------------------------- 軌跡
def reverse_samples(times, positions, velocities=None, accelerations=None):
    """把時間參數化軌跡反向：q'(t) = q(T - t)。

    times 遞增、從 0 開始。回傳 (times', positions', velocities', accelerations')；
    速度取負號，加速度符號不變（d²/dt² q(T-t) = q''(T-t)）。
    """
    total = times[-1]
    t_new = [total - t for t in reversed(times)]
    pos_new = [list(p) for p in reversed(positions)]
    vel_new = [[-v for v in p] for p in reversed(velocities)] if velocities else None
    acc_new = [list(p) for p in reversed(accelerations)] if accelerations else None
    return t_new, pos_new, vel_new, acc_new


# ---------------------------------------------------------------- URDF FK（獨立於 MoveIt，作交叉驗證）
class UrdfChain:
    """解析 URDF，計算 base→tip 的齊次變換（revolute / continuous / prismatic / fixed）。"""

    def __init__(self, urdf_xml, base, tip):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        self.limits = {}
        self.vel_limits = {}
        for j in root.findall("joint"):
            child = j.find("child").get("link")
            origin = j.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            axis_el = j.find("axis")
            axis = [float(v) for v in axis_el.get("xyz").split()] if axis_el is not None else [1, 0, 0]
            lim = j.find("limit")
            if lim is not None and j.get("type") in ("revolute", "prismatic"):
                self.limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
            if lim is not None and lim.get("velocity") is not None:
                self.vel_limits[j.get("name")] = float(lim.get("velocity"))
            by_child[child] = {
                "name": j.get("name"), "type": j.get("type"),
                "parent": j.find("parent").get("link"),
                "origin": make_tf(rpy_to_matrix(*rpy), xyz), "axis": axis,
            }
        chain = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"URDF 中找不到從 {tip} 到 {base} 的鏈")
            chain.append(by_child[link])
            link = by_child[link]["parent"]
        self.chain = list(reversed(chain))
        self.active_joints = [j["name"] for j in self.chain if j["type"] != "fixed"]

    def fk(self, q):
        """q: {joint_name: value}"""
        t = np.eye(4)
        for j in self.chain:
            t = t @ j["origin"]
            if j["type"] in ("revolute", "continuous"):
                t = t @ make_tf(axis_angle(j["axis"], q[j["name"]]))
            elif j["type"] == "prismatic":
                t = t @ make_tf(None, np.asarray(j["axis"]) * q[j["name"]])
        return t
