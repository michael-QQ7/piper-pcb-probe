"""把 config.Scene / ProbeTool 轉成 MoveIt 規劃場景訊息與 RViz 標記。"""

import numpy as np
from geometry_msgs.msg import Point, Pose, Vector3
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AllowedCollisionMatrix,
    AttachedCollisionObject,
    CollisionObject,
    ObjectColor,
    PlanningScene,
)
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from . import geometry as g

PROBE_OBJECT_ID = "wc_probe_tool"
PROBE_TIP_ID = "wc_probe_tip"      # 彈簧針頭（工具有 compliant_tip 時才建立）；接觸模式只放行它與 PCB 接觸
OBJECT_PREFIX = "wc_"


def matrix_to_pose(t):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in t[:3, 3])
    q = g.matrix_to_quat(t[:3, :3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
    return p


def pose_to_matrix(p):
    return g.make_tf(g.quat_to_matrix([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]),
                     [p.position.x, p.position.y, p.position.z])


def _color(id_, rgba):
    c = ObjectColor()
    c.id = id_
    c.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
    return c


def collision_object(scene, obj, frame_id):
    co = CollisionObject()
    co.header.frame_id = frame_id
    co.id = obj.id
    sp = SolidPrimitive()
    if obj.type == "box":
        sp.type = SolidPrimitive.BOX
        sp.dimensions = [float(v) for v in obj.size]
    else:
        sp.type = SolidPrimitive.CYLINDER
        sp.dimensions = [float(obj.size[0]), float(obj.size[1])]  # [height, radius]
    co.primitives = [sp]
    co.primitive_poses = [matrix_to_pose(scene.object_tf(obj))]
    co.pose.orientation.w = 1.0
    co.operation = CollisionObject.ADD
    return co


def probe_attached_object(tool, profile):
    """探針以 AttachedCollisionObject 附著在法蘭上：隨手臂移動、參與碰撞檢查，在 RViz 中可見。"""
    co = CollisionObject()
    co.header.frame_id = profile.flange_link
    co.id = PROBE_OBJECT_ID
    co.pose.orientation.w = 1.0
    for seg in tool.segments:
        sp = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                            dimensions=[seg.z_to - seg.z_from, seg.radius])
        co.primitives.append(sp)
        co.primitive_poses.append(matrix_to_pose(g.make_tf(None, [0.0, 0.0, (seg.z_from + seg.z_to) / 2])))
    co.operation = CollisionObject.ADD
    aco = AttachedCollisionObject()
    aco.link_name = profile.flange_link
    aco.object = co
    aco.touch_links = list(profile.tool_touch_links)
    return aco


def probe_tip_attached_object(tool, profile):
    """彈簧針頭段（針尖往法蘭方向 compliant_tip.length）。沒有 compliant_tip → None。"""
    ct = tool.compliant_tip
    if ct is None:
        return None
    tip_z = float(tool.tip_xyz_rpy[2])
    co = CollisionObject()
    co.header.frame_id = profile.flange_link
    co.id = PROBE_TIP_ID
    co.pose.orientation.w = 1.0
    co.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[ct.length, ct.radius]))
    co.primitive_poses.append(matrix_to_pose(g.make_tf(None, [0.0, 0.0, tip_z - ct.length / 2])))
    co.operation = CollisionObject.ADD
    aco = AttachedCollisionObject()
    aco.link_name = profile.flange_link
    aco.object = co
    aco.touch_links = list(profile.tool_touch_links) + [PROBE_OBJECT_ID]
    return aco


def removal_diff(existing_world_ids, existing_attached_ids, frame_id):
    """移除先前由本工具建立的物件（id 以 wc_ 開頭），其他物件不動。"""
    ps = PlanningScene()
    ps.is_diff = True
    ps.robot_state.is_diff = True
    for oid in existing_world_ids:
        if oid.startswith(OBJECT_PREFIX):
            co = CollisionObject()
            co.header.frame_id = frame_id
            co.id = oid
            co.operation = CollisionObject.REMOVE
            ps.world.collision_objects.append(co)
    for oid in existing_attached_ids:
        if oid.startswith(OBJECT_PREFIX):
            aco = AttachedCollisionObject()
            aco.object.id = oid
            aco.object.operation = CollisionObject.REMOVE
            ps.robot_state.attached_collision_objects.append(aco)
            # 卸下後物件會留在世界中，同時移除
            co = CollisionObject()
            co.header.frame_id = frame_id
            co.id = oid
            co.operation = CollisionObject.REMOVE
            ps.world.collision_objects.append(co)
    return ps


def addition_diff(scene, tool, profile):
    ps = PlanningScene()
    ps.is_diff = True
    ps.robot_state.is_diff = True
    for obj in scene.objects:
        ps.world.collision_objects.append(collision_object(scene, obj, profile.base_frame))
        ps.object_colors.append(_color(obj.id, obj.color))
    ps.robot_state.attached_collision_objects.append(probe_attached_object(tool, profile))
    ps.object_colors.append(_color(PROBE_OBJECT_ID, tool.color))
    tip = probe_tip_attached_object(tool, profile)
    if tip is not None:
        ps.robot_state.attached_collision_objects.append(tip)
        ps.object_colors.append(_color(PROBE_TIP_ID, [0.95, 0.85, 0.2, 1.0]))
    return ps


def acm_with_allowed(acm, pairs):
    """在既有 ACM 上加入允許接觸的成對名稱（例如 base_link ↔ 工作台），回傳新的 ACM 訊息。

    MoveIt 的 PlanningScene diff 若帶 ACM 會整份取代，所以必須從目前的 ACM 擴充。
    """
    names = list(acm.entry_names)
    table = {n: list(e.enabled) for n, e in zip(acm.entry_names, acm.entry_values)}
    default = dict(zip(acm.default_entry_names, acm.default_entry_values))
    for a, b in pairs:
        for n in (a, b):
            if n not in table:
                for k in names:
                    table[k].append(bool(default.get(k, False) and default.get(n, False)))
                names.append(n)
                table[n] = [False] * len(names)
        ia, ib = names.index(a), names.index(b)
        table[a][ib] = True
        table[b][ia] = True
    out = AllowedCollisionMatrix()
    out.entry_names = names
    out.entry_values = [AllowedCollisionEntry(enabled=table[n]) for n in names]
    out.default_entry_names = list(acm.default_entry_names)
    out.default_entry_values = list(acm.default_entry_values)
    return out


def acm_allowed(acm, a, b):
    names = list(acm.entry_names)
    if a not in names or b not in names:
        return False
    return bool(acm.entry_values[names.index(a)].enabled[names.index(b)])


# ---------------------------------------------------------------- RViz 標記
def _rgba(r, g_, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g_), b=float(b), a=float(a))


def _pt(v):
    return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def markers(scene, frame_id, stamp, target=None, targets=None, status="", sequence=None):
    """PCB 座標軸、全部測點（球 + 名稱）、目標測點的法線、預接近點與接近直線、狀態文字。

    文字只用 ASCII（容器內 RViz 字型沒有中文字形），且不含空白。
    """
    arr = MarkerArray()
    counters = {}   # 每個 namespace 固定編號，重送時以 ADD 取代舊標記
    for ns in ("pcb_frame", "test_points", "target", "status", "sequence"):
        # RViz 2 的 DELETEALL 依 namespace 清除（實測），逐一清除後再加入
        clr = Marker()
        clr.header.frame_id = frame_id
        clr.ns = ns
        clr.action = Marker.DELETEALL
        arr.markers.append(clr)

    def new(ns, typ):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = stamp
        m.ns = ns
        m.id = counters.get(ns, 0)
        counters[ns] = m.id + 1
        m.type = typ
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        arr.markers.append(m)
        return m

    t = scene.t_base_pcb
    origin = t[:3, 3]
    for axis, col in ((0, (1, 0, 0)), (1, (0, 1, 0)), (2, (0, 0, 1))):
        m = new("pcb_frame", Marker.ARROW)
        m.points = [_pt(origin), _pt(origin + t[:3, axis] * 0.03)]
        m.scale = Vector3(x=0.002, y=0.004, z=0.006)
        m.color = _rgba(*col)
    lab = new("pcb_frame", Marker.TEXT_VIEW_FACING)
    lab.pose.position = _pt(origin + np.array([0, 0, 0.012]))
    lab.scale.z = 0.008
    lab.color = _rgba(1, 1, 1)
    lab.text = "pcb"

    seq = sequence or {}
    state_col = {"pass": (0.2, 0.9, 0.2), "fail": (1.0, 0.2, 0.2), "refused": (0.9, 0.2, 0.9),
                 "planned": (0.3, 0.7, 1.0), "error": (1.0, 0.5, 0.0)}
    many = len(scene.test_points) > 12
    for name, tp in scene.test_points.items():
        p = t[:3, :3] @ np.asarray(tp.xyz) + t[:3, 3]
        is_target = name == target
        s = new("test_points", Marker.SPHERE)
        s.pose.position = _pt(p)
        d = 0.004 if is_target else (0.0015 if many else 0.0025)
        s.scale = Vector3(x=d, y=d, z=d)
        st = (seq.get("states") or {}).get(name)
        if is_target:
            s.color = _rgba(1.0, 0.85, 0.0)
        elif st in state_col:
            s.color = _rgba(*state_col[st])
        else:
            s.color = _rgba(0.9, 0.9, 0.9)
        if many and not is_target:
            continue
        txt = new("test_points", Marker.TEXT_VIEW_FACING)
        txt.pose.position = _pt(p + np.array([0, 0, 0.008]))
        txt.scale.z = 0.006
        txt.color = s.color
        txt.text = name

    order = seq.get("order") or []
    pts = []
    for name in order:
        if name in scene.test_points:
            tp = scene.test_points[name]
            n = t[:3, :3] @ np.asarray(tp.normal)
            pts.append(t[:3, :3] @ np.asarray(tp.xyz) + t[:3, 3] + n * 0.003)
    if len(pts) > 1:
        path = new("sequence", Marker.LINE_STRIP)
        path.points = [_pt(v) for v in pts]
        path.scale.x = 0.0006
        path.color = _rgba(1.0, 0.55, 0.0, 0.8)

    if target and targets:
        p, n = targets["surface"], targets["normal"]
        arrow = new("target", Marker.ARROW)
        arrow.points = [_pt(p), _pt(p + n * 0.025)]
        arrow.scale = Vector3(x=0.0012, y=0.003, z=0.004)
        arrow.color = _rgba(0.1, 0.6, 1.0)
        line = new("target", Marker.LINE_STRIP)
        line.points = [_pt(targets["hover"][:3, 3]), _pt(targets["stop"][:3, 3])]
        line.scale.x = 0.0008
        line.color = _rgba(1.0, 0.4, 0.0)
        hv = new("target", Marker.SPHERE)
        hv.pose.position = _pt(targets["hover"][:3, 3])
        hv.scale = Vector3(x=0.003, y=0.003, z=0.003)
        hv.color = _rgba(1.0, 0.4, 0.0)

    if status:
        st = new("status", Marker.TEXT_VIEW_FACING)
        st.pose.position = _pt(origin + t[:3, :3] @ np.array([scene.board_size[0] + 0.05, scene.board_size[1] / 2, 0.09]))
        st.scale.z = 0.014
        if status.startswith(("REFUSED", "FAIL")):
            st.color = _rgba(1.0, 0.3, 0.3)          # 拒絕 / 失敗：紅
        elif status.startswith("DONE") and "refused=0" not in status:
            st.color = _rgba(1.0, 0.85, 0.2)         # 序列完成但有被拒絕的焊盤：黃
        else:
            st.color = _rgba(0.3, 1.0, 0.3)
        st.text = status.replace(" ", "_")   # RViz 2（humble）文字標記遇空白只顯示其中一個詞（實測），改用底線
    return arr
