"""ROS 模型中的 J6 末端參考座標系：獨立解析 URDF 做 FK，並與官方 SDK（pyAgxArm）的修正 DH 比對。

不依賴 ROS；只讀 agx_arm_urdf 的 piper_x_description.urdf 與參數檔中的 SDK MDH 表。
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .params import URDF_DIR


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array(
        [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
    )


def _axis_angle(a, t: float) -> np.ndarray:
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


class UrdfChain:
    def __init__(self, urdf: Path, tip: str = "link6"):
        root = ET.parse(str(urdf)).getroot()
        by_child = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            ax = j.find("axis")
            by_child[j.find("child").get("link")] = {
                "name": j.get("name"),
                "type": j.get("type"),
                "parent": j.find("parent").get("link"),
                "xyz": [float(v) for v in o.get("xyz").split()],
                "rpy": [float(v) for v in o.get("rpy").split()],
                "axis": [float(v) for v in ax.get("xyz").split()] if ax is not None else None,
            }
        chain, link = [], tip
        while link in by_child:
            chain.append(by_child[link])
            link = by_child[link]["parent"]
        self.root = link
        self.joints = list(reversed(chain))
        self.movable = [j for j in self.joints if j["type"] in ("revolute", "continuous", "prismatic")]

    def fk(self, q) -> np.ndarray:
        T = np.eye(4)
        k = 0
        for j in self.joints:
            A = np.eye(4)
            A[:3, :3] = _rpy(*j["rpy"])
            A[:3, 3] = j["xyz"]
            T = T @ A
            if j["type"] in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = _axis_angle(j["axis"], q[k])
                T = T @ R
                k += 1
        return T


def mdh_fk(mdh, q) -> np.ndarray:
    T = np.eye(4)
    for (d, a, al, off), qi in zip(mdh, q):
        th = qi + off
        ca, sa, ct, st = math.cos(al), math.sin(al), math.cos(th), math.sin(th)
        T = T @ np.array([[ct, -st, 0, a], [ca * st, ca * ct, -sa, -sa * d], [sa * st, sa * ct, ca, ca * d], [0, 0, 0, 1]])
    return T


def piper_x_chain() -> UrdfChain:
    return UrdfChain(URDF_DIR / "piper_x" / "urdf" / "piper_x_description.urdf", "link6")


def compare_urdf_sdk(mdh, n: int = 200, seed: int = 1, span: float = 1.5) -> dict:
    """T_link6^-1 · T_sdk_flange 在隨機姿態下是否為常數；回傳常數變換與最大偏差。"""
    ch = piper_x_chain()
    rng = np.random.default_rng(seed)
    rel = []
    for _ in range(n):
        q = rng.uniform(-span, span, 6)
        rel.append(np.linalg.inv(ch.fk(q)) @ mdh_fk(mdh, q))
    R = np.array(rel)
    mean = R.mean(0)
    return {"T_link6_sdkflange": mean, "max_dev": float(np.abs(R - mean).max()), "n": n, "root": ch.root, "joints": [j["name"] for j in ch.joints]}


def joint6_axis_in_link6() -> list[float]:
    j6 = [j for j in piper_x_chain().joints if j["name"] == "joint6"][0]
    return j6["axis"]
