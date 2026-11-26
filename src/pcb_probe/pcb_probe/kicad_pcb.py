"""KiCad `.kicad_pcb` 解析（純 Python，不依賴 KiCad、ROS）。

支援 KiCad 5（`module`）與 KiCad 6 / 7 / 8 / 9（`footprint`）的 S-expression 板檔：
元件編號、封裝、焊盤編號 / 類型 / 形狀 / 尺寸 / 鑽孔、焊盤中心、旋轉角、網路、板面（正 / 反）、
板框（Edge.Cuts）、板厚、鑽孔 / 貼片原點（aux axis origin）。

座標約定（已用 KiCad 7.0.11 pcbnew API 逐焊盤比對，見 test/test_kicad_pcb.py）：

  KiCad 座標  單位 mm，x 向右、y **向下**，原點在圖紙左上角。角度單位度，螢幕上逆時針為正。
              檔案中焊盤 (at x y [angle])：x, y 是相對封裝原點、在「封裝未旋轉」座標系的局部位置；
              angle 是焊盤的**絕對**方向（已含封裝旋轉）。反面封裝的焊盤局部座標已是翻面後（鏡射）的值，
              所以正反面用同一個公式：
                  p_global = p_fp + Rk(θ_fp) · p_local，   Rk(θ) = [[cos θ, sin θ], [−sin θ, cos θ]]
              （KiCad RotatePoint：y 向下時此矩陣即螢幕上的逆時針旋轉）
  PCB 座標    本專案 pcb 座標系（config/scenes/*.yaml）：單位 mm（匯出時另給 m），x 向右、y **向上**，
              原點可選板框左下角（預設）、aux axis（鑽孔 / 貼片原點）、grid origin、圖紙原點或指定點：
                  x_pcb = x_k − x0，  y_pcb = y0 − y_k
              y 翻轉後逆時針仍為正，所以角度不變。z = 0 為正面（頂面）銅面，反面焊盤 z = −板厚，法線 −z。

可探測性：焊盤銅層 + 對應面阻焊開窗（F.Mask / B.Mask）才算該面可探測；NPTH 不可探測；
THT（*.Cu）兩面皆可。是否實際可達由運動規劃（MoveIt）決定，本模組只給幾何與電氣資訊。
"""

import fnmatch
import math
import os
import re
from dataclasses import dataclass, field

# ---------------------------------------------------------------- S-expression
_TOKEN = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+')


class Str(str):
    """引號字串（與符號區分，例如 pad 編號 "1" 與數字 1）。"""


def _unescape(s):
    out, i = [], 0
    while i < len(s):
        c = s[i]
        if c == "\\" and i + 1 < len(s):
            n = s[i + 1]
            out.append({"n": "\n", "t": "\t", "r": "\r"}.get(n, n))
            i += 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def parse_sexpr(text):
    """S-expression → 巢狀 list；原子為 str（引號字串為 Str）。"""
    stack = [[]]
    for m in _TOKEN.finditer(text):
        tok = m.group(0)
        if tok == "(":
            stack.append([])
        elif tok == ")":
            if len(stack) < 2:
                raise KicadParseError(f"多餘的 ')'（位置 {m.start()}）")
            node = stack.pop()
            stack[-1].append(node)
        elif tok[0] == '"':
            stack[-1].append(Str(_unescape(tok[1:-1])))
        else:
            stack[-1].append(tok)
    if len(stack) != 1:
        raise KicadParseError(f"括號未閉合（缺 {len(stack) - 1} 個 ')'）")
    return stack[0]


class KicadParseError(ValueError):
    """板檔格式錯誤或不支援。"""


def _children(node, name):
    return [c for c in node[1:] if isinstance(c, list) and c and c[0] == name]


def _child(node, name):
    for c in node[1:]:
        if isinstance(c, list) and c and c[0] == name:
            return c
    return None


def _atoms(node):
    return [c for c in node[1:] if not isinstance(c, list)]


def _num(node, idx=1, default=0.0):
    try:
        return float(node[idx])
    except (IndexError, TypeError, ValueError):
        return default


def _xy(node, default=(0.0, 0.0)):
    if node is None:
        return default
    return (_num(node, 1), _num(node, 2))


# ---------------------------------------------------------------- 幾何
def rot_k(x, y, deg):
    """KiCad RotatePoint：y 向下的座標中，逆時針（螢幕）旋轉 deg 度。"""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return x * c + y * s, -x * s + y * c


def norm_deg(a):
    """角度正規化到 (−180, 180]。"""
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return 0.0 if abs(a) < 1e-12 else a


def _arc_points_3(s, m, e, n=36):
    """KiCad 6+ 三點圓弧（start, mid, end）→ 取樣點。"""
    (x1, y1), (x2, y2), (x3, y3) = s, m, e
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-12:
        return [s, m, e]
    ux = ((x1 ** 2 + y1 ** 2) * (y2 - y3) + (x2 ** 2 + y2 ** 2) * (y3 - y1) + (x3 ** 2 + y3 ** 2) * (y1 - y2)) / d
    uy = ((x1 ** 2 + y1 ** 2) * (x3 - x2) + (x2 ** 2 + y2 ** 2) * (x1 - x3) + (x3 ** 2 + y3 ** 2) * (x2 - x1)) / d
    r = math.hypot(x1 - ux, y1 - uy)
    a1, a2, a3 = (math.atan2(y - uy, x - ux) for x, y in (s, m, e))

    def sweep(a, b):  # a → b 的逆向（數學正向）角度，[0, 2π)
        return (b - a) % (2 * math.pi)
    total = sweep(a1, a3)
    if sweep(a1, a2) > total:      # mid 不在正向 a1→a3 之間 → 走另一個方向
        total -= 2 * math.pi
    return [(ux + r * math.cos(a1 + total * k / n), uy + r * math.sin(a1 + total * k / n)) for k in range(n + 1)]


def _arc_points_legacy(center, start, angle, n=36):
    """KiCad 5 圓弧：(start=圓心) (end=起點) (angle=掃角，正值 = 螢幕順時針)。"""
    cx, cy = center
    sx, sy = start[0] - cx, start[1] - cy
    out = []
    for k in range(n + 1):
        x, y = rot_k(sx, sy, -angle * k / n)
        out.append((cx + x, cy + y))
    return out


def _shape_points(node):
    """gr_* / fp_* 圖形 → 取樣點（KiCad 座標，所屬座標系由呼叫端決定）。"""
    kind = node[0][3:]   # line / rect / arc / circle / poly
    if kind == "line":
        return [_xy(_child(node, "start")), _xy(_child(node, "end"))]
    if kind == "rect":
        (x1, y1), (x2, y2) = _xy(_child(node, "start")), _xy(_child(node, "end"))
        return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    if kind == "circle":
        c = _xy(_child(node, "center"))
        e = _xy(_child(node, "end"))
        r = math.hypot(e[0] - c[0], e[1] - c[1])
        return [(c[0] + r * math.cos(2 * math.pi * k / 72), c[1] + r * math.sin(2 * math.pi * k / 72)) for k in range(72)]
    if kind == "arc":
        if _child(node, "mid") is not None:
            return _arc_points_3(_xy(_child(node, "start")), _xy(_child(node, "mid")), _xy(_child(node, "end")))
        ang = _child(node, "angle")
        return _arc_points_legacy(_xy(_child(node, "start")), _xy(_child(node, "end")), _num(ang) if ang else 0.0)
    if kind == "poly":
        pts = []
        p = _child(node, "pts")
        for item in (p[1:] if p else []):
            if isinstance(item, list) and item[0] == "xy":
                pts.append(_xy(item))
            elif isinstance(item, list) and item[0] == "arc":
                pts.extend(_arc_points_3(_xy(_child(item, "start")), _xy(_child(item, "mid")), _xy(_child(item, "end"))))
        return pts
    return []


def _layer_of(node):
    lay = _child(node, "layer")
    return str(lay[1]) if lay and len(lay) > 1 else ""


# ---------------------------------------------------------------- 資料模型
@dataclass
class Pad:
    ref: str                 # 所屬元件編號
    number: str              # 焊盤編號（可能為空字串，例如基準點 / 安裝孔）
    pad_type: str            # smd | thru_hole | np_thru_hole | connect
    shape: str               # circle | rect | oval | roundrect | trapezoid | custom | chamfered_rect
    local_xy: tuple          # 封裝局部座標（mm，KiCad 方向，封裝未旋轉）
    angle_rel: float         # 相對封裝的焊盤角（度）
    size: tuple              # (w, h) mm
    drill: float             # 鑽孔直徑 mm（橢圓孔取短邊）；無則 0
    layers: list             # 原始層名
    net_code: int            # 網路編號（KiCad 9+ 可能沒有 → -1）
    net: str                 # 網路名稱（無網路 = ""）
    pinfunction: str = ""
    pintype: str = ""
    kicad_xy: tuple = (0.0, 0.0)    # 全域 KiCad 座標 mm
    angle: float = 0.0              # 絕對角（度，(−180, 180]）
    pcb_xy: tuple = (0.0, 0.0)      # PCB 座標 mm（y 向上）
    copper: tuple = ()              # ("top",) / ("bottom",) / ("top", "bottom")
    exposed: tuple = ()             # 有銅且阻焊開窗的面 → 可探測面

    @property
    def name(self):
        """測點名稱：REF.PAD（無編號時只用 REF）。"""
        return f"{self.ref}.{self.number}" if self.number else self.ref

    @property
    def side(self):
        if len(self.copper) == 2:
            return "both"
        return self.copper[0] if self.copper else "none"

    @property
    def probeable(self):
        return self.pad_type != "np_thru_hole" and bool(self.exposed)


@dataclass
class Footprint:
    ref: str
    value: str
    lib_id: str
    layer: str               # F.Cu | B.Cu
    kicad_xy: tuple
    angle: float             # 度，(−180, 180]
    attrs: list              # smd / through_hole / board_only / exclude_from_pos_files / exclude_from_bom / dnp / virtual
    pads: list = field(default_factory=list)
    pcb_xy: tuple = (0.0, 0.0)
    description: str = ""

    @property
    def side(self):
        return "bottom" if self.layer.startswith("B.") else "top"

    @property
    def dnp(self):
        return "dnp" in self.attrs


@dataclass
class Board:
    path: str
    version: int
    generator: str
    thickness_mm: float
    nets: dict                       # code → name
    footprints: list
    edge_polylines: list             # Edge.Cuts 每個圖形的取樣折線（KiCad 座標）；矩形 / 圓為閉合
    aux_axis_origin: tuple = None
    grid_origin: tuple = None
    origin_mode: str = "board_lower_left"
    origin_kicad: tuple = (0.0, 0.0)
    warnings: list = field(default_factory=list)

    # ------------------------------------------------------------ 查詢
    @property
    def edge_points(self):
        return [pt for pl in self.edge_polylines for pt in pl]

    def pads(self):
        return [p for f in self.footprints for p in f.pads]

    def footprint(self, ref):
        for f in self.footprints:
            if f.ref == ref:
                return f
        raise KeyError(ref)

    def pad(self, name):
        for p in self.pads():
            if p.name == name:
                return p
        raise KeyError(name)

    def outline_bbox_kicad(self):
        """板框外接矩形（KiCad 座標，Edge.Cuts 中心線）：(xmin, ymin, xmax, ymax)。"""
        pts = self.edge_points or [p.kicad_xy for p in self.pads()]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return (min(xs), min(ys), max(xs), max(ys))

    def board_size_mm(self):
        x0, y0, x1, y1 = self.outline_bbox_kicad()
        return (x1 - x0, y1 - y0)

    def outline_bbox_pcb(self):
        x0, y0, x1, y1 = self.outline_bbox_kicad()
        a = self.to_pcb((x0, y1))
        b = self.to_pcb((x1, y0))
        return (a[0], a[1], b[0], b[1])

    # ------------------------------------------------------------ 座標
    def to_pcb(self, kxy):
        return (kxy[0] - self.origin_kicad[0], self.origin_kicad[1] - kxy[1])

    def to_kicad(self, pxy):
        return (pxy[0] + self.origin_kicad[0], self.origin_kicad[1] - pxy[1])

    def set_origin(self, mode="board_lower_left"):
        """mode：board_lower_left | aux_axis | grid | page | [x, y]（KiCad 座標 mm）。重新計算全部 PCB 座標。"""
        if isinstance(mode, (list, tuple)):
            o, label = (float(mode[0]), float(mode[1])), "custom"
        elif mode == "board_lower_left":
            x0, _, _, y1 = self.outline_bbox_kicad()
            o, label = (x0, y1), mode
        elif mode == "aux_axis":
            if self.aux_axis_origin is None:
                raise KicadParseError("板檔沒有 aux_axis_origin（鑽孔 / 貼片原點），請在 KiCad 設定或改用 board_lower_left")
            o, label = self.aux_axis_origin, mode
        elif mode == "grid":
            if self.grid_origin is None:
                raise KicadParseError("板檔沒有 grid_origin")
            o, label = self.grid_origin, mode
        elif mode == "page":
            o, label = (0.0, 0.0), mode
        else:
            raise KicadParseError(f"未知的原點模式 {mode!r}")
        self.origin_kicad, self.origin_mode = (float(o[0]), float(o[1])), label
        for f in self.footprints:
            f.pcb_xy = self.to_pcb(f.kicad_xy)
            for p in f.pads:
                p.pcb_xy = self.to_pcb(p.kicad_xy)
        return self


# ---------------------------------------------------------------- 解析
_COPPER = {"F.Cu": "top", "B.Cu": "bottom"}


def _pad_sides(layers, pad_type):
    lay = set(layers)
    copper, mask = set(), set()
    if pad_type != "np_thru_hole":
        if lay & {"*.Cu", "F&B.Cu"}:
            copper = {"top", "bottom"}
        else:
            copper = {_COPPER[x] for x in lay if x in _COPPER}
    if lay & {"*.Mask", "F&B.Mask"}:
        mask = {"top", "bottom"}
    else:
        mask = {"top" for x in lay if x == "F.Mask"} | {"bottom" for x in lay if x == "B.Mask"}
    order = ("top", "bottom")
    return tuple(s for s in order if s in copper), tuple(s for s in order if s in copper and s in mask)


def _footprint_texts(fp):
    """reference / value：KiCad 8+ 用 (property "Reference" ...)，KiCad 5–7 用 (fp_text reference ...)。"""
    out = {}
    for pr in _children(fp, "property"):
        a = _atoms(pr)
        if len(a) >= 2:
            out[str(a[0])] = str(a[1])
    for t in _children(fp, "fp_text"):
        a = _atoms(t)
        if len(a) >= 2 and a[0] in ("reference", "value"):
            out.setdefault(a[0].capitalize(), str(a[1]))
    return out


def _parse_pad(node, ref, fp_xy, fp_angle, nets):
    a = _atoms(node)
    number = str(a[0]) if len(a) > 0 else ""
    pad_type = str(a[1]) if len(a) > 1 else ""
    shape = str(a[2]) if len(a) > 2 else ""
    at = _child(node, "at")
    lx, ly = _xy(at)
    abs_angle = _num(at, 3, 0.0) if at is not None and len(at) > 3 else 0.0
    size = _xy(_child(node, "size"))
    drill = 0.0
    d = _child(node, "drill")
    if d is not None:
        nums = [float(x) for x in _atoms(d) if re.fullmatch(r"-?[0-9.]+", str(x))]
        drill = min(nums) if nums else 0.0
    lay = _child(node, "layers")
    layers = [str(x) for x in _atoms(lay)] if lay else []
    net_code, net = -1, ""
    n = _child(node, "net")
    if n is not None:
        na = _atoms(n)
        if len(na) >= 2:
            net_code, net = int(float(na[0])), str(na[1])
        elif len(na) == 1:       # KiCad 9/10 可能只寫名稱，或只寫編號
            if isinstance(na[0], Str) or not re.fullmatch(r"-?\d+", str(na[0])):
                net = str(na[0])
            else:
                net_code = int(na[0])
                net = nets.get(net_code, "")
    pf = _child(node, "pinfunction")
    pt = _child(node, "pintype")
    dx, dy = rot_k(lx, ly, fp_angle)
    copper, exposed = _pad_sides(layers, pad_type)
    return Pad(ref=ref, number=number, pad_type=pad_type, shape=shape, local_xy=(lx, ly),
               angle_rel=norm_deg(abs_angle - fp_angle), size=size, drill=drill, layers=layers,
               net_code=net_code, net=net, pinfunction=str(pf[1]) if pf and len(pf) > 1 else "",
               pintype=str(pt[1]) if pt and len(pt) > 1 else "",
               kicad_xy=(fp_xy[0] + dx, fp_xy[1] + dy), angle=norm_deg(abs_angle),
               copper=copper, exposed=exposed)


def load_board(path, origin="board_lower_left"):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    return parse_board(text, path=path, origin=origin)


def parse_board(text, path="<string>", origin="board_lower_left"):
    root = parse_sexpr(text)
    if not root or not isinstance(root[0], list) or root[0][0] != "kicad_pcb":
        raise KicadParseError(f"{path}: 不是 KiCad 板檔（第一個節點應為 kicad_pcb）")
    pcb = root[0]
    ver = _child(pcb, "version")
    version = int(_num(ver)) if ver else 0
    gen = _child(pcb, "generator") or _child(pcb, "host")
    generator = " ".join(str(x) for x in _atoms(gen)) if gen else ""
    general = _child(pcb, "general")
    th = _child(general, "thickness") if general else None
    warnings = []
    thickness = _num(th) if th else 1.6
    if not th:
        warnings.append("板檔沒有 general.thickness，板厚採預設 1.6 mm")

    nets = {}
    for n in _children(pcb, "net"):
        na = _atoms(n)
        if len(na) >= 2:
            nets[int(float(na[0]))] = str(na[1])

    setup = _child(pcb, "setup")
    aux = _xy(_child(setup, "aux_axis_origin"), None) if setup else None
    grid = _xy(_child(setup, "grid_origin"), None) if setup else None

    edge = []
    for kind in ("gr_line", "gr_rect", "gr_arc", "gr_circle", "gr_poly"):
        for g in _children(pcb, kind):
            if _layer_of(g) == "Edge.Cuts":
                pts = _shape_points(g)
                if kind in ("gr_rect", "gr_circle", "gr_poly") and pts:
                    pts = pts + [pts[0]]
                edge.append(pts)

    footprints = []
    for fp in _children(pcb, "footprint") + _children(pcb, "module"):
        a = _atoms(fp)
        lib_id = str(a[0]) if a else ""
        layer = _layer_of(fp) or "F.Cu"
        at = _child(fp, "at")
        fxy = _xy(at)
        fang = _num(at, 3, 0.0) if at is not None and len(at) > 3 else 0.0
        texts = _footprint_texts(fp)
        ref = texts.get("Reference", "")
        attr = _child(fp, "attr")
        attrs = [str(x) for x in _atoms(attr)] if attr else []
        descr = _child(fp, "descr")
        f = Footprint(ref=ref, value=texts.get("Value", ""), lib_id=lib_id, layer=layer, kicad_xy=fxy,
                      angle=norm_deg(fang), attrs=attrs, description=str(descr[1]) if descr and len(descr) > 1 else "")
        for p in _children(fp, "pad"):
            f.pads.append(_parse_pad(p, ref, fxy, fang, nets))
        # 封裝內的 Edge.Cuts（例如板邊連接器的缺口）
        for kind in ("fp_line", "fp_rect", "fp_arc", "fp_circle", "fp_poly"):
            for g in _children(fp, kind):
                if _layer_of(g) == "Edge.Cuts":
                    pl = []
                    for x, y in _shape_points(g):
                        dx, dy = rot_k(x, y, fang)
                        pl.append((fxy[0] + dx, fxy[1] + dy))
                    edge.append(pl)
        if not ref:
            warnings.append(f"封裝 {lib_id} @ {fxy} 沒有 Reference")
        footprints.append(f)

    if not edge:
        warnings.append("沒有 Edge.Cuts 板框，板子範圍以焊盤外接矩形代替")
    refs = [f.ref for f in footprints if f.ref]
    dup = sorted({r for r in refs if refs.count(r) > 1})
    if dup:
        warnings.append(f"元件編號重複：{dup}")
    board = Board(path=path, version=version, generator=generator, thickness_mm=thickness, nets=nets,
                  footprints=footprints, edge_polylines=edge, aux_axis_origin=aux, grid_origin=grid, warnings=warnings)
    return board.set_origin(origin)


# ---------------------------------------------------------------- 篩選
@dataclass
class PadFilter:
    """選擇要探測的焊盤。清單內容支援 fnmatch 萬用字元（TP*、R?、/MCU/*）。空清單 = 不限制。"""
    refs: list = field(default_factory=list)
    exclude_refs: list = field(default_factory=list)
    nets: list = field(default_factory=list)
    exclude_nets: list = field(default_factory=list)
    pads: list = field(default_factory=list)          # 完整名稱 REF.PAD
    pad_types: list = field(default_factory=lambda: ["smd", "thru_hole"])
    side: str = "top"                                   # 探針從哪一面接觸：top | bottom
    require_net: bool = True                            # 排除無網路與 unconnected-*
    include_dnp: bool = False

    @classmethod
    def from_dict(cls, d):
        d = dict(d or {})
        unknown = set(d) - set(cls.__dataclass_fields__)
        if unknown:
            raise KicadParseError(f"焊盤篩選條件有未知欄位 {sorted(unknown)}")
        if d.get("side", "top") not in ("top", "bottom"):
            raise KicadParseError(f"side 只能是 top 或 bottom，實際 {d['side']!r}")
        return cls(**d)

    def reason_excluded(self, fp, pad):
        """回傳排除原因（字串）或 None（選中）。"""
        def any_match(name, pats):
            return any(fnmatch.fnmatchcase(name, p) for p in pats)
        if self.refs and not any_match(fp.ref, self.refs):
            return "ref 不在選擇清單"
        if self.exclude_refs and any_match(fp.ref, self.exclude_refs):
            return "ref 被排除"
        if self.pads and not any_match(pad.name, self.pads):
            return "焊盤不在選擇清單"
        if fp.dnp and not self.include_dnp:
            return "DNP（不貼裝）"
        if pad.pad_type not in self.pad_types:
            return f"焊盤類型 {pad.pad_type} 不在 {self.pad_types}"
        if self.require_net and (not pad.net or pad.net.startswith("unconnected-")):
            return "無網路（未連接）"
        if self.nets and not any_match(pad.net, self.nets):
            return "網路不在選擇清單"
        if self.exclude_nets and any_match(pad.net, self.exclude_nets):
            return "網路被排除"
        if self.side not in pad.exposed:
            return f"{self.side} 面沒有裸露銅（銅 {list(pad.copper)}、可探測面 {list(pad.exposed)}）"
        return None


def select_pads(board, flt):
    """回傳 (selected [Pad], excluded [(name, reason)])，依元件編號、焊盤編號排序。"""
    if isinstance(flt, dict):
        flt = PadFilter.from_dict(flt)
    sel, exc = [], []
    for fp in board.footprints:
        for p in fp.pads:
            r = flt.reason_excluded(fp, p)
            if r is None:
                sel.append(p)
            else:
                exc.append((p.name, r))
    key = _natural_key
    sel.sort(key=lambda p: (key(p.ref), key(p.number)))
    exc.sort(key=lambda e: key(e[0]))
    return sel, exc


def _natural_key(s):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


# ---------------------------------------------------------------- 測點（pcb 座標系，單位 m）
def pad_probe_point(board, pad, side="top"):
    """焊盤在 pcb 座標系的探測點與外法線（m）：正面 z=0、法線 +z；反面 z=−板厚、法線 −z。"""
    x, y = pad.pcb_xy
    if side == "top":
        return [x / 1000.0, y / 1000.0, 0.0], [0.0, 0.0, 1.0]
    return [x / 1000.0, y / 1000.0, -board.thickness_mm / 1000.0], [0.0, 0.0, -1.0]


# ---------------------------------------------------------------- 匯出
CSV_FIELDS = ["name", "ref", "pad", "value", "footprint", "fp_side", "pad_type", "shape", "net", "net_code",
              "x_mm", "y_mm", "angle_deg", "size_x_mm", "size_y_mm", "drill_mm", "copper", "exposed",
              "kicad_x_mm", "kicad_y_mm", "local_x_mm", "local_y_mm", "fp_angle_deg", "pinfunction"]


def pad_record(board, fp, p):
    return {
        "name": p.name, "ref": p.ref, "pad": p.number, "value": fp.value, "footprint": fp.lib_id,
        "fp_side": fp.side, "pad_type": p.pad_type, "shape": p.shape, "net": p.net, "net_code": p.net_code,
        "x_mm": round(p.pcb_xy[0], 6), "y_mm": round(p.pcb_xy[1], 6), "angle_deg": round(p.angle, 6),
        "size_x_mm": p.size[0], "size_y_mm": p.size[1], "drill_mm": p.drill,
        "copper": "+".join(p.copper), "exposed": "+".join(p.exposed),
        "kicad_x_mm": round(p.kicad_xy[0], 6), "kicad_y_mm": round(p.kicad_xy[1], 6),
        "local_x_mm": p.local_xy[0], "local_y_mm": p.local_xy[1], "fp_angle_deg": fp.angle,
        "pinfunction": p.pinfunction,
    }


def board_summary(board):
    w, h = board.board_size_mm()
    return {
        "source": os.path.basename(board.path), "format_version": board.version, "generator": board.generator,
        "thickness_mm": board.thickness_mm, "board_size_mm": [round(w, 6), round(h, 6)],
        "origin": {"mode": board.origin_mode, "kicad_xy_mm": list(board.origin_kicad),
                   "note": "pcb 座標：x 向右、y 向上（KiCad y 向下已翻轉），z=0 為頂面"},
        "outline_bbox_pcb_mm": [round(v, 6) for v in board.outline_bbox_pcb()],
        "aux_axis_origin_kicad_mm": list(board.aux_axis_origin) if board.aux_axis_origin else None,
        "footprints": len(board.footprints), "pads": len(board.pads()), "nets": len(board.nets),
        "warnings": list(board.warnings),
    }


def to_json_dict(board, pads=None):
    """pads=None → 全部焊盤。"""
    chosen = {id(p) for p in pads} if pads is not None else None
    fps = []
    for fp in board.footprints:
        pl = [pad_record(board, fp, p) for p in fp.pads if chosen is None or id(p) in chosen]
        if chosen is not None and not pl:
            continue
        fps.append({"ref": fp.ref, "value": fp.value, "footprint": fp.lib_id, "side": fp.side,
                    "x_mm": round(fp.pcb_xy[0], 6), "y_mm": round(fp.pcb_xy[1], 6), "angle_deg": fp.angle,
                    "attrs": fp.attrs, "pads": pl})
    return {"board": board_summary(board), "footprints": fps}


def write_csv(board, path, pads=None):
    import csv
    chosen = {id(p) for p in pads} if pads is not None else None
    rows = [pad_record(board, fp, p) for fp in board.footprints for p in fp.pads
            if chosen is None or id(p) in chosen]
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(rows)
    return len(rows)
