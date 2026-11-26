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
    description: dict = field(default_factory=dict)   # 官方 URDF 位置（離線可達性 / 探針 xacro）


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
        description=d.get("description", {}) or {},
    )


# ---------------------------------------------------------------- 探針工具
@dataclass
class ToolSegment:
    name: str
    radius: float
    z_from: float
    z_to: float


@dataclass
class CompliantTip:
    """彈簧針頭（可壓縮段）：從針尖往法蘭方向 length 長、半徑 radius；行程 travel。

    接觸模式下只放行這一段與 PCB 的碰撞（ACM），其餘探針本體照常碰撞檢查。"""
    radius: float
    length: float
    travel: float


@dataclass
class ProbeTool:
    name: str
    path: str
    tip_xyz_rpy: list
    segments: list
    color: list
    compliant_tip: CompliantTip = None
    assumptions: dict = field(default_factory=dict)   # 參數狀態（assumption / design / measured）與來源

    @property
    def tip_distance(self):
        """法蘭面到針尖的距離（沿工具 z 軸）。"""
        return float(self.tip_xyz_rpy[2])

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
    ct = None
    if d.get("compliant_tip"):
        c = d["compliant_tip"]
        try:
            ct = CompliantTip(float(c["radius"]), float(c["length"]), float(c["travel"]))
        except (KeyError, TypeError, ValueError) as exc:
            raise ConfigError(f"{w}: compliant_tip 需要 radius / length / travel 數值") from exc
        if min(ct.radius, ct.length, ct.travel) <= 0 or ct.travel > ct.length:
            raise ConfigError(f"{w}: compliant_tip 尺寸無效（travel 不可大於 length）")
        rigid_end = max(s.z_to for s in segs)
        if abs(rigid_end - (tip[2] - ct.length)) > 1e-6:
            raise ConfigError(f"{w}: 剛性段末端 z={rigid_end} 應等於針尖 z − compliant_tip.length = {tip[2] - ct.length}")
    elif abs(max(s.z_to for s in segs) - tip[2]) > 1e-6:
        raise ConfigError(f"{w}: 最後一段 z_to={max(s.z_to for s in segs)} 應等於針尖 z={tip[2]}")
    return ProbeTool(d.get("name", name), path, tip, segs, _vec(d.get("color", [0.85, 0.65, 0.13, 1.0]), 4, w),
                     ct, d.get("assumptions") or {})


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
    meta: dict = field(default_factory=dict)   # KiCad 焊盤資訊（ref / pad / net / side / footprint …）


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
    kicad: dict = field(default_factory=dict)        # KiCad 來源摘要（檔案、原點、篩選、排除清單）
    pose_source: dict = field(default_factory=dict)  # T_base_pcb 來源（manual / 標定檔）

    @property
    def thickness(self):
        return float(self.board_size[2])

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
    t_base_pcb, pose_source = _pcb_pose(pose, path, w)
    b = _req(pcb, "board", w + " pcb")
    kicad_info, kicad_points = {}, {}
    if pcb.get("kicad"):
        kicad_info, kicad_points, ksize = _kicad_points(pcb["kicad"], path, w)
        if "size" in b:
            bsize = _vec(b["size"], 3, w + " pcb.board.size")
            tol = float(pcb["kicad"].get("size_tolerance", 0.0002))
            if any(abs(a - c) > tol for a, c in zip(bsize, ksize)):
                raise ConfigError(f"{w}: pcb.board.size {bsize} 與 KiCad 板框 / 板厚 {ksize} 不一致（容差 {tol} m）")
        else:
            bsize = ksize
    else:
        bsize = _vec(_req(b, "size", w + " pcb.board"), 3, w + " pcb.board.size")
    board = SceneObject(b.get("id", "wc_pcb"), "pcb", "box", bsize,
                        [bsize[0] / 2, bsize[1] / 2, -bsize[2] / 2], [0, 0, 0],
                        _vec(b.get("color", [0.05, 0.45, 0.15, 1.0]), 4, w))

    tps = dict(kicad_points)
    manual_tps = pcb.get("test_points") or {}
    if not manual_tps and not tps:
        raise ConfigError(f"{w} pcb 缺少欄位 test_points（或 kicad 來源）")
    for tp_name, tp in manual_tps.items():
        if tp_name in tps:
            raise ConfigError(f"{w}: 測點 {tp_name} 與 KiCad 焊盤名稱重複")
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
                 board, bsize, tps, objects, table_id, kicad_info, pose_source)


def _config_relative(rel, scene_path):
    """設定中的相對路徑：先找設定根目錄（config/），再找場景檔所在目錄。"""
    if os.path.isabs(rel):
        return rel
    for base in (config_root(), os.path.dirname(scene_path)):
        cand = os.path.join(base, rel)
        if os.path.isfile(cand):
            return cand
    return os.path.join(config_root(), rel)


def _pcb_pose(pose, scene_path, w):
    """pcb.pose：{xyz, rpy}（手動）或 {calibration: calib/<檔>.yaml}（標定結果）。"""
    if "calibration" in pose:
        from .calibration import Calibration, CalibrationError
        cpath = _config_relative(pose["calibration"], scene_path)
        if not os.path.isfile(cpath):
            raise ConfigError(f"{w}: 找不到標定檔 {cpath}")
        try:
            cal = Calibration.load(cpath)
        except CalibrationError as exc:
            raise ConfigError(f"{w}: 標定檔無效：{exc}") from exc
        return cal.t_base_pcb, {"type": "calibration", "file": cpath, "method": cal.method,
                                "synthetic": cal.synthetic, "quality": cal.quality}
    xyz = _vec(_req(pose, "xyz", w + " pcb.pose"), 3, w + " pcb.pose.xyz")
    rpy = _vec(pose.get("rpy", [0, 0, 0]), 3, w + " pcb.pose.rpy")
    return g.tf_from_xyz_rpy(xyz, rpy), {"type": "manual", "xyz": xyz, "rpy": rpy}


def _kicad_points(k, scene_path, w):
    """pcb.kicad：{file, origin, select{...}} → (摘要, {焊盤名: TestPoint}, 板尺寸 [x, y, 厚] m)。"""
    from .kicad_pcb import KicadParseError, PadFilter, load_board, pad_probe_point, select_pads
    kpath = _config_relative(_req(k, "file", w + " pcb.kicad"), scene_path)
    try:
        board = load_board(kpath, origin=k.get("origin", "board_lower_left"))
        flt = PadFilter.from_dict(k.get("select", {}))
    except (OSError, KicadParseError) as exc:
        raise ConfigError(f"{w}: KiCad 來源錯誤：{exc}") from exc
    sel, exc_list = select_pads(board, flt)
    if not sel:
        raise ConfigError(f"{w}: KiCad 篩選後沒有任何焊盤（排除 {len(exc_list)} 個）")
    fps = {f.ref: f for f in board.footprints}
    pts = {}
    for p in sel:
        xyz, n = pad_probe_point(board, p, flt.side)
        fp = fps[p.ref]
        pts[p.name] = TestPoint(p.name, xyz, n, p.net, meta={
            "source": "kicad", "ref": p.ref, "pad": p.number, "net": p.net, "side": flt.side,
            "pad_type": p.pad_type, "shape": p.shape, "footprint": fp.lib_id, "value": fp.value,
            "angle_deg": p.angle, "size_mm": list(p.size), "pcb_xy_mm": list(p.pcb_xy)})
    bw, bh = board.board_size_mm()
    ox, oy, _, _ = board.outline_bbox_pcb()
    info = {"file": kpath, "format_version": board.version, "origin": board.origin_mode,
            "board_size_mm": [bw, bh], "thickness_mm": board.thickness_mm, "side": flt.side,
            "selected": [p.name for p in sel], "excluded": [{"pad": a, "reason": b} for a, b in exc_list],
            "warnings": board.warnings}
    if abs(ox) > 1e-6 or abs(oy) > 1e-6:
        # 原點不在板左下角時，板子碰撞模型（以左下角為原點）會錯位，要求使用 board_lower_left
        raise ConfigError(f"{w}: pcb.kicad.origin={board.origin_mode} 的原點不在板框左下角"
                          f"（板框左下角在 ({ox:.3f}, {oy:.3f}) mm）；場景的 pcb 座標系定義為板左下角，請用 board_lower_left")
    return info, pts, [bw / 1000.0, bh / 1000.0, board.thickness_mm / 1000.0]


def validate_test_point(scene, tp, margin=0.0):
    """測點必須落在板面範圍內、位於板面（正面 z=0、法線 +z；反面 z=−板厚、法線 −z）。回傳錯誤訊息或 None。"""
    x, y, z = tp.xyz
    bx, by, _ = scene.board_size
    if not (-margin <= x <= bx + margin and -margin <= y <= by + margin):
        return f"測點 {tp.name} ({x * 1e3:.1f}, {y * 1e3:.1f}) mm 不在板面範圍 [0, {bx * 1e3:.0f}] × [0, {by * 1e3:.0f}] mm 內"
    bottom = tp.normal[2] < 0
    z_expect = -scene.thickness if bottom else 0.0
    if abs(z - z_expect) > 1e-6:
        face = "反面 z=−板厚" if bottom else "板面 z=0"
        return f"測點 {tp.name} 的 z={z * 1e3:.2f} mm，應位於{face}（{z_expect * 1e3:.2f} mm）"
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
    mode = a.setdefault("mode", "standoff")
    if mode not in ("standoff", "contact"):
        raise ConfigError(f"任務設定 {path}: approach.mode 只能是 standoff 或 contact，實際 {mode}")
    if mode == "contact":
        ov = float(a.get("contact_overtravel", -1))
        if not 0.0 <= ov <= 0.003:
            raise ConfigError(f"任務設定 {path}: contact 模式需要 approach.contact_overtravel ∈ [0, 3 mm]，實際 {ov}")
    cm = a.setdefault("cartesian_mode", "auto")
    if cm not in ("auto", "server", "chunked"):
        raise ConfigError(f"任務設定 {path}: approach.cartesian_mode 只能是 auto / server / chunked")
    return d


def stop_offset(task_cfg):
    """停止點相對焊盤表面沿法線的位移（m）：standoff = +間隙；contact = −超行程（彈簧針壓縮量）。"""
    a = task_cfg["approach"]
    if a.get("mode", "standoff") == "contact":
        return -float(a["contact_overtravel"])
    return float(a["standoff_gap"])


def check_tool_for_task(tool, task_cfg):
    """接觸模式要求工具有彈簧針頭段，且超行程不超過其行程。回傳錯誤訊息或 None。"""
    a = task_cfg["approach"]
    if a.get("mode", "standoff") != "contact":
        return None
    if tool.compliant_tip is None:
        return f"工具 {tool.name} 沒有 compliant_tip（彈簧針頭），不能用接觸模式"
    ov = float(a["contact_overtravel"])
    if ov > tool.compliant_tip.travel:
        return f"超行程 {ov * 1e3:.2f} mm 大於彈簧針頭行程 {tool.compliant_tip.travel * 1e3:.2f} mm"
    return None


# ---------------------------------------------------------------- 多焊盤序列 / 量測
SEQUENCE_DEFAULTS = {
    "tool": None, "scene": "pcb_kicad_demo", "variant": "nominal", "task": "multi_pad",
    "measurement": "mock_demo", "points": [], "order": "nearest_2opt",
    "execution": {"mode": "dry_run", "on_refuse": "skip", "return_home": True, "max_points": 0},
    "measurement_kind": "voltage", "reference_net": "GND",
    "safety": {"allowed_sim_plugins": ["mock_components/GenericSystem"], "allow_hardware": False},
    "contact": {"monitor": "simulated"},
    "arms": [{"id": "arm0"}],
}


def load_sequence(name):
    """config/sequence/<name>.yaml：序列設定（場景、工具、任務、量測、順序、執行模式、安全、雙臂預留）。"""
    path, d = _load("sequence", name)
    w = f"序列設定 {path}"
    out = copy.deepcopy(SEQUENCE_DEFAULTS)
    for k, v in d.items():
        if k in ("execution", "safety", "contact") and isinstance(v, dict):
            out[k].update(v)
        else:
            out[k] = v
    out["_path"] = path
    ex = out["execution"]
    if ex["mode"] not in ("dry_run", "sim", "hardware"):
        raise ConfigError(f"{w}: execution.mode 只能是 dry_run / sim / hardware，實際 {ex['mode']}")
    if ex["on_refuse"] not in ("skip", "abort"):
        raise ConfigError(f"{w}: execution.on_refuse 只能是 skip / abort")
    if out["order"] not in ("as_listed", "nearest", "nearest_2opt"):
        raise ConfigError(f"{w}: order 只能是 as_listed / nearest / nearest_2opt")
    if out["contact"].get("monitor") != "simulated":
        raise ConfigError(f"{w}: 本階段只有 contact.monitor: simulated（力 / 電流 / 開關監測為預留介面）")
    arms = out.get("arms") or []
    if not arms or any("id" not in a for a in arms):
        raise ConfigError(f"{w}: arms 至少一支且每支要有 id")
    return out


def load_measurement_cfg(name):
    """config/measurement/<name>.yaml：量測後端與網路期望值。"""
    path, d = _load("measurement", name)
    d["_path"] = path
    if d.get("backend", "mock") not in ("mock", "scpi_dmm", "adc"):
        raise ConfigError(f"量測設定 {path}: 未知 backend {d.get('backend')}")
    return d
