"""參數檔讀取。

YAML 中的數值可寫成 `{value: x, status: manual|mesh|design|pending, source: ..., note: ...}`，
也可直接寫數值。`val()` 取值；status 為 pending 且 value 為 null 的欄位被取用時直接報錯，
避免把「待確認」的尺寸默默當成已知值。
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

MECH_DIR = Path(__file__).resolve().parents[1]
PARAMS_DIR = MECH_DIR / "params"
REPO_DIR = MECH_DIR.parent
URDF_DIR = REPO_DIR / "src" / "agx_arm_ros" / "src" / "agx_arm_description" / "agx_arm_urdf"


class PendingValueError(ValueError):
    """取用了 status: pending 且沒有數值的參數。"""


def load(name: str) -> dict:
    path = PARAMS_DIR / name
    with path.open(encoding="utf-8") as f:
        return yaml.safe_load(f)


def val(node: Any, path: str = "?") -> Any:
    if isinstance(node, dict) and "value" in node:
        if node["value"] is None:
            raise PendingValueError(f"{path} 為待確認（status={node.get('status')}），沒有可用數值：{node.get('note', '')}")
        return node["value"]
    return node


def get(tree: dict, dotted: str) -> Any:
    node: Any = tree
    for key in dotted.split("."):
        node = node[key]
    return val(node, dotted)


def status(tree: dict, dotted: str) -> str:
    node: Any = tree
    for key in dotted.split("."):
        node = node[key]
    return node.get("status", "design") if isinstance(node, dict) else "design"


def collect_status(tree: Any, prefix: str = "") -> list[tuple[str, Any, str, str]]:
    """列出所有帶 status 的欄位：(路徑, 值, status, source)。"""
    out: list[tuple[str, Any, str, str]] = []
    if isinstance(tree, dict):
        if "status" in tree and "value" in tree:
            out.append((prefix, tree["value"], tree["status"], str(tree.get("source", ""))))
            return out
        for k, v in tree.items():
            out.extend(collect_status(v, f"{prefix}.{k}" if prefix else str(k)))
    return out


def interface() -> dict:
    return load("piperx_interface.yaml")


def tool(name: str = "probe_tool_v01.yaml") -> dict:
    return load(name)
