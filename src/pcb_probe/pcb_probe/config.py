"""讀取並驗證 YAML 設定。

四類設定互相獨立：
  robots/<name>.yaml   機型專屬：規劃群組、末端 link、法蘭、控制器、launch 參數、TCP 設定方式
  tools/<name>.yaml    探針工具：相對法蘭的幾何與針尖（TCP）
  scenes/<name>.yaml   工作站：工作台、PCB 位姿、板子、測點、元件、夾具、場景變體
  task/<name>.yaml     任務參數：間隙、接近距離、速度、驗證容差
名稱可以是上述目錄下的檔名（不含 .yaml），也可以是檔案路徑。
"""

import copy
import os
from dataclasses import dataclass, field

import numpy as np
import yaml

from . import geometry as g


class ConfigError(ValueError):
    """設定檔內容錯誤（啟動前即拒絕）。"""


def config_root():
    env = os.environ.get("PCB_PROBE_CONFIG_DIR")
    if env:
        return env
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("pcb_probe"), "config")
    except Exception:  # noqa: BLE001  未 source 工作空間時退回原始碼目錄
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")


def resolve(kind, name):
    if os.path.sep in name or name.endswith((".yaml", ".yml")):
        path = name
    else:
        path = os.path.join(config_root(), kind, name + ".yaml")
    if not os.path.isfile(path):
        raise ConfigError(f"找不到 {kind} 設定：{path}")
    return path


def _load(kind, name):
    path = resolve(kind, name)
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return path, data


def _req(d, key, where):
    if key not in d:
        raise ConfigError(f"{where} 缺少欄位 {key}")
    return d[key]


def _vec(v, n, where):
    if not isinstance(v, (list, tuple)) or len(v) != n:
        raise ConfigError(f"{where} 應為長度 {n} 的數列，實際為 {v!r}")
    try:
        return [float(x) for x in v]
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{where} 含非數值：{v!r}") from exc


# ---------------------------------------------------------------- 機型
@dataclass
class RobotProfile:
    name: str
    path: str
    planning_group: str
    base_frame: str
    ik_link: str
    flange_link: str
    joint_names: list
    joint_state_topic: str
    tool_touch_links: list
    mount_touch_links: list
    controller_list_service: str
    required_controllers: list
    tcp_mode: str
    tcp_launch_arg: str
    default_tool: str
    launch: dict
    raw: dict = field(repr=False, default_factory=dict)


def load_robot(name):
    path, d = _load("robots", name)
    w = f"機型設定 {path}"
    m = _req(d, "moveit", w)
    c = d.get("controllers", {})
    tcp = d.get("tcp", {"mode": "compose"})
    mode = tcp.get("mode", "compose")
    if mode not in ("launch_arg", "compose"):
        raise ConfigError(f"{w}: tcp.mode 只能是 launch_arg 或 compose，實際為 {mode}")
    return RobotProfile(
        name=d.get("name", os.path.splitext(os.path.basename(path))[0]),
        path=path,
        planning_group=_req(m, "planning_group", w),
        base_frame=_req(m, "base_frame", w),
        ik_link=_req(m, "ik_link", w),
        flange_link=_req(m, "flange_link", w),
        joint_names=list(_req(m, "joint_names", w)),
        joint_state_topic=m.get("joint_state_topic", "/joint_states"),
        tool_touch_links=list(m.get("tool_touch_links", [])),
        mount_touch_links=list(m.get("mount_touch_links", [])),
        controller_list_service=c.get("list_service", "/controller_manager/list_controllers"),
        required_controllers=list(c.get("required_active", [])),
        tcp_mode=mode,
        tcp_launch_arg=tcp.get("launch_arg", ""),
        default_tool=d.get("default_tool", "probe_demo"),
        launch=d.get("launch", {}),
        raw=d,
    )


# ---------------------------------------------------------------- 探針工具
@dataclass
class ToolSegment:
    name: str
    radius: float
    z_from: float
    z_to: float


@dataclass
class ProbeTool:
    name: str
    path: str
    tip_xyz_rpy: list
    segments: list
    color: list

    @property
    def t_flange_tip(self):
        return g.tf_from_xyz_rpy(self.tip_xyz_rpy[:3], self.tip_xyz_rpy[3:])

    def tcp_offset_arg(self):
        """官方 agx_arm tcp_offset 格式字串 [x, y, z, rx, ry, rz]。"""
        return "[" + ", ".join(f"{v:.6f}" for v in self.tip_xyz_rpy) + "]"


def load_tool(name):
    path, d = _load("tools", name)
    w = f"工具設定 {path}"
    tip = _vec(_req(d, "tip_xyz_rpy", w), 6, w + " tip_xyz_rpy")
    segs = []
    for i, s in enumerate(_req(d, "segments", w)):
        seg = ToolSegment(s["name"], float(s["radius"]), float(s["z_from"]), float(s["z_to"]))
        if seg.radius <= 0 or seg.z_to <= seg.z_from:
            raise ConfigError(f"{w}: segments[{i}] 尺寸無效")
        segs.append(seg)
    if not segs:
        raise ConfigError(f"{w}: segments 不可為空")
    return ProbeTool(d.get("name", name), path, tip, segs, _vec(d.get("color", [0.85, 0.65, 0.13, 1.0]), 4, w))


# ---------------------------------------------------------------- 場景
@dataclass
class SceneObject:
    id: str
    frame: str            # base | pcb
    type: str             # box | cylinder
    size: list            # box: [x, y, z]；cylinder: [height, radius]
    xyz: list
    rpy: list
    color: list


@dataclass
class TestPoint:
    name: str
    xyz: list             # pcb 座標系
    normal: list          # pcb 座標系，單位向量
    note: str = ""


@dataclass
class Scene:
    name: str
    path: str
    variant: str
    variant_description: str
    t_base_pcb: np.ndarray
    board: SceneObject
    board_size: list
    test_points: dict
    objects: list          # 全部世界碰撞物件（含 board、元件、夾具、工作台、變體障礙物）
    table_id: str

    def test_point(self, name):
        if name not in self.test_points:
            raise ConfigError(f"場景 {self.name} 沒有測點 {name}；可用：{', '.join(self.test_points)}")
        return self.test_points[name]

    def object_tf(self, obj):
        t_local = g.tf_from_xyz_rpy(obj.xyz, obj.rpy)
        return self.t_base_pcb @ t_local if obj.frame == "pcb" else t_local


def _object(o, default_frame, where):
    typ = o.get("type", "box")
    if typ == "box":
        size = _vec(_req(o, "size", where), 3, where + " size")
    elif typ == "cylinder":
        size = [float(_req(o, "height", where)), float(_req(o, "radius", where))]
    else:
        raise ConfigError(f"{where}: 不支援的形狀 {typ}")
    if min(size) <= 0:
        raise ConfigError(f"{where}: 尺寸必須為正")
    return SceneObject(
        id=_req(o, "id", where), frame=o.get("frame", default_frame), type=typ, size=size,
        xyz=_vec(o.get("xyz", [0, 0, 0]), 3, where + " xyz"),
        rpy=_vec(o.get("rpy", [0, 0, 0]), 3, where + " rpy"),
        color=_vec(o.get("color", [0.6, 0.6, 0.6, 1.0]), 4, where + " color"),
    )


def load_scene(name, variant="nominal"):
    path, d = _load("scenes", name)
    w = f"場景設定 {path}"
    variants = d.get("variants", {"nominal": {}}) or {"nominal": {}}
    if variant not in variants:
        raise ConfigError(f"{w}: 沒有變體 {variant}；可用：{', '.join(variants)}")
    var = copy.deepcopy(variants[variant] or {})

    pcb = _req(d, "pcb", w)
    pose = var.get("pcb_pose", _req(pcb, "pose", w + " pcb"))
    t_base_pcb = g.tf_from_xyz_rpy(_vec(pose["xyz"], 3, w + " pcb.pose.xyz"),
                                   _vec(pose.get("rpy", [0, 0, 0]), 3, w + " pcb.pose.rpy"))
    b = _req(pcb, "board", w + " pcb")
    bsize = _vec(_req(b, "size", w + " pcb.board"), 3, w + " pcb.board.size")
    board = SceneObject(b.get("id", "wc_pcb"), "pcb", "box", bsize,
                        [bsize[0] / 2, bsize[1] / 2, -bsize[2] / 2], [0, 0, 0],
                        _vec(b.get("color", [0.05, 0.45, 0.15, 1.0]), 4, w))

    tps = {}
    for tp_name, tp in (_req(pcb, "test_points", w + " pcb") or {}).items():
        xyz = _vec(tp["xyz"], 3, f"{w} 測點 {tp_name}.xyz")
        n = np.array(_vec(tp.get("normal", [0, 0, 1]), 3, f"{w} 測點 {tp_name}.normal"))
        if np.linalg.norm(n) < 1e-9:
            raise ConfigError(f"{w}: 測點 {tp_name} 法線長度為 0")
        n = n / np.linalg.norm(n)
        tps[tp_name] = TestPoint(tp_name, xyz, n.tolist(), tp.get("note", ""))

    objects = [board]
    table = d.get("table")
    table_id = ""
    if table:
        table_id = table.get("id", "wc_table")
        objects.append(_object(dict(table, id=table_id, type="box"), "base", w + " table"))
    for i, o in enumerate(pcb.get("components", []) or []):
        objects.append(_object(o, "pcb", f"{w} pcb.components[{i}]"))
    for i, o in enumerate(d.get("fixture", []) or []):
        objects.append(_object(o, "pcb", f"{w} fixture[{i}]"))
    for i, o in enumerate(var.get("obstacles", []) or []):
        objects.append(_object(o, "pcb", f"{w} variants.{variant}.obstacles[{i}]"))
    ids = [o.id for o in objects]
    dup = {i for i in ids if ids.count(i) > 1}
    if dup:
        raise ConfigError(f"{w}: 物件 id 重複 {sorted(dup)}")
    for o in objects:
        if not o.id.startswith("wc_"):
            raise ConfigError(f"{w}: 物件 id {o.id} 必須以 wc_ 開頭（用來辨識並清除本工具建立的物件）")

    return Scene(d.get("name", name), path, variant, var.get("description", ""), t_base_pcb,
                 board, bsize, tps, objects, table_id)


def validate_test_point(scene, tp, margin=0.0):
    """測點必須落在板面範圍內、位於板面（z=0）。回傳錯誤訊息或 None。"""
    x, y, z = tp.xyz
    bx, by, _ = scene.board_size
    if not (-margin <= x <= bx + margin and -margin <= y <= by + margin):
        return f"測點 {tp.name} ({x * 1e3:.1f}, {y * 1e3:.1f}) mm 不在板面範圍 [0, {bx * 1e3:.0f}] × [0, {by * 1e3:.0f}] mm 內"
    if abs(z) > 1e-6:
        return f"測點 {tp.name} 的 z={z * 1e3:.2f} mm，應位於板面 z=0"
    return None


# ---------------------------------------------------------------- 任務參數
def load_task(name):
    path, d = _load("task", name)
    d["_path"] = path
    a = d.setdefault("approach", {})
    for key in ("standoff_gap", "approach_distance", "cartesian_step"):
        if float(a.get(key, 0)) <= 0:
            raise ConfigError(f"任務設定 {path}: approach.{key} 必須為正")
    if a["standoff_gap"] > 0.05:
        raise ConfigError(f"任務設定 {path}: standoff_gap {a['standoff_gap']} m 過大（> 50 mm）")
    return d
