"""探針任務：規劃到測點上方 → 沿板面法線直線接近 → 停在間隙 / 接觸 → 沿原路徑回撤（→ 回到起點）。

單測點（第二階段）與多焊盤序列（第三階段 sequence.py）共用本模組：plan_target() 對任意測點（含 KiCad 焊盤）
規劃並驗證，execute() 執行已驗證的軌跡。

原則：
  * 先把全部軌跡規劃並驗證完，才開始執行；任一檢查失敗就拒絕執行並給出原因碼與說明。
  * 碰撞檢查全程開啟：IK（avoid_collisions）、Cartesian（avoid_collisions）、轉移軌跡逐點與內插檢查。
  * 回撤 = 接近軌跡逐點反向（同一組關節狀態，已通過碰撞檢查），回到起點 = 轉移軌跡反向。
  * 任務只透過 RobotProfile 取得規劃群組、末端 link、法蘭、控制器等機型資訊。
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np
from moveit_msgs.msg import MoveItErrorCodes, PlanningScene, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from . import geometry as g
from . import scene as sc
from . import trajectory as tj
from .config import check_tool_for_task, stop_offset, validate_test_point
from .moveit_io import duration_msg, duration_s, error_name, retime_uniform

# 原因碼（exit code：0 成功；2 規劃階段拒絕；3 執行失敗；1 系統 / 設定錯誤；4 安全聯鎖拒絕執行）
CODES = {
    "OK": "成功",
    "CONFIG_INVALID": "設定錯誤",
    "SYSTEM_NOT_READY": "MoveIt / 控制器未就緒",
    "SCENE_MISSING": "規劃場景缺少碰撞模型",
    "TCP_MISMATCH": "launch 的 TCP 與探針針尖定義不一致",
    "START_STATE_INVALID": "目前狀態已碰撞或超限",
    "TARGET_UNREACHABLE": "測點不可達（停止位姿 IK 無解）",
    "HOVER_UNREACHABLE": "預接近位姿不可達",
    "HOVER_IN_COLLISION": "預接近位姿碰撞",
    "APPROACH_BLOCKED": "直線接近路徑被障礙物擋住",
    "APPROACH_INCOMPLETE": "直線接近路徑不完整（非碰撞：IK / 關節限位 / 奇異）",
    "APPROACH_DEVIATION": "直線接近路徑偏離直線或姿態超差",
    "TRANSFER_PLAN_FAILED": "無法規劃到預接近位姿的無碰撞路徑",
    "EXECUTION_FAILED": "軌跡執行失敗",
    "HARDWARE_NOT_ALLOWED": "偵測到非模擬硬體或未授權模式，拒絕送出軌跡",
    "SAFETY_CHECK_FAILED": "無法確認硬體為模擬（安全檢查失敗），拒絕送出軌跡",
    "CONTACT_NOT_DETECTED": "到達接觸點但接觸監測未確認接觸",
    "MEASUREMENT_FAILED": "量測介面回報錯誤",
}
STAGE = {"TARGET_UNREACHABLE": 0, "HOVER_UNREACHABLE": 1, "HOVER_IN_COLLISION": 1,
         "APPROACH_INCOMPLETE": 2, "APPROACH_BLOCKED": 2, "APPROACH_DEVIATION": 2,
         "TRANSFER_PLAN_FAILED": 3}
EXIT_CODES = {"OK": 0, "EXECUTION_FAILED": 3, "CONFIG_INVALID": 1, "SYSTEM_NOT_READY": 1,
              "SCENE_MISSING": 1, "TCP_MISMATCH": 1, "HARDWARE_NOT_ALLOWED": 4, "SAFETY_CHECK_FAILED": 4,
              "CONTACT_NOT_DETECTED": 3, "MEASUREMENT_FAILED": 3}


def exit_code(code):
    return EXIT_CODES.get(code, 2)


@dataclass
class Outcome:
    code: str
    message: str
    details: dict = field(default_factory=dict)

    @property
    def ok(self):
        return self.code == "OK"

    def as_dict(self):
        return {"code": self.code, "summary": CODES.get(self.code, ""), "message": self.message,
                "details": self.details}


@dataclass
class ProbePlan:
    point: str
    yaw_deg: float
    targets: dict
    start: list
    q_hover: list
    segments: list            # [(name, RobotTrajectory)]
    metrics: dict


def _r(v, n=6):
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_r(x, n) for x in v]
    return round(float(v), n)


def trajectory_joints(rt, joint_names):
    jt = rt.joint_trajectory
    idx = [list(jt.joint_names).index(j) for j in joint_names]
    return [[float(p.positions[i]) for i in idx] for p in jt.points]


def trajectory_duration(rt):
    pts = rt.joint_trajectory.points
    return duration_s(pts[-1].time_from_start) if pts else 0.0


def build_trajectory(joint_names, qs, times, velocities=None):
    out = RobotTrajectory()
    out.joint_trajectory.joint_names = list(joint_names)
    for i, (q, t) in enumerate(zip(qs, times)):
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in q]
        if velocities is not None:
            pt.velocities = [float(x) for x in velocities[i]]
        pt.time_from_start = duration_msg(float(t))
        out.joint_trajectory.points.append(pt)
    return out


def reversed_trajectory(rt):
    """沿原路徑反向：同一組關節點、時間反轉（速度取負、加速度不變）。"""
    jt = rt.joint_trajectory
    n = len(jt.joint_names)
    times = [duration_s(p.time_from_start) for p in jt.points]
    pos = [list(p.positions) for p in jt.points]
    vel = [list(p.velocities) for p in jt.points] if all(len(p.velocities) == n for p in jt.points) else None
    acc = [list(p.accelerations) for p in jt.points] if all(len(p.accelerations) == n for p in jt.points) else None
    t2, p2, v2, a2 = g.reverse_samples(times, pos, vel, acc)
    out = RobotTrajectory()
    out.joint_trajectory.header = jt.header
    out.joint_trajectory.joint_names = list(jt.joint_names)
    for i, t in enumerate(t2):
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in p2[i]]
        if v2:
            pt.velocities = [float(x) for x in v2[i]]
        if a2:
            pt.accelerations = [float(x) for x in a2[i]]
        pt.time_from_start = duration_msg(t)
        out.joint_trajectory.points.append(pt)
    return out


class ProbeTask:
    def __init__(self, io, profile, tool, scene, task_cfg, log=print):
        self.io = io
        self.p = profile
        self.tool = tool
        self.scene = scene
        self.cfg = task_cfg
        self.log = log
        self.t_ik_tip = None
        self.chain = None
        self.prepare_info = {}
        self.status = ""
        self.on_stop = None   # 可選回呼 on_stop(q)：針尖停在測點（間隙 / 接觸點）時呼叫（驗收比對 TF、序列量測）
        self.marker_sequence = None   # 多焊盤序列的 RViz 標記狀態 {order: [...], states: {名稱: pass|fail|…}}
        self.cart_mode = None         # server | chunked（prepare 時決定）

    # ============================================================ 準備
    def prepare(self, apply_scene=True, ready_timeout=60.0):
        err = check_tool_for_task(self.tool, self.cfg)
        if err:
            return Outcome("CONFIG_INVALID", err)
        mode = self.cfg["approach"].get("cartesian_mode", "auto")
        server_ok = self.io.supports_cartesian_scaling()
        self.cart_mode = ("server" if server_ok else "chunked") if mode == "auto" else mode
        self.prepare_info["cartesian_mode"] = self.cart_mode
        self.prepare_info["server_cartesian_scaling"] = server_ok
        self.prepare_info["approach_mode"] = self.cfg["approach"].get("mode", "standoff")
        self.prepare_info["stop_offset_m"] = stop_offset(self.cfg)
        ok, msg = self.io.wait_ready(ready_timeout)
        if not ok:
            return Outcome("SYSTEM_NOT_READY", msg)
        if apply_scene:
            self.apply_scene()
        missing = self.check_scene()
        if missing:
            return Outcome("SCENE_MISSING", f"規劃場景缺少：{missing}（碰撞檢查需要工作台 / PCB / 夾具 / 探針模型）",
                           {"missing": missing})
        # TCP：T_ik_tip = inv(T_flange_ik) @ T_flange_tip（法蘭到 ik_link 由 FK 實測）
        q = self.io.current_joints()
        fk = self.io.fk(q, [self.p.flange_link, self.p.ik_link])
        t_flange_ik = g.inv_tf(fk[self.p.flange_link]) @ fk[self.p.ik_link]
        self.t_ik_tip = g.inv_tf(t_flange_ik) @ self.tool.t_flange_tip
        pos_err, rot_err = g.tf_error(self.t_ik_tip, np.eye(4))
        self.prepare_info["tcp"] = {
            "mode": self.p.tcp_mode,
            "flange_to_ik_link_xyz_m": _r(t_flange_ik[:3, 3]),
            "tool_tip_in_flange_xyz_rpy": self.tool.tip_xyz_rpy,
            "residual_ik_to_tip_pos_m": pos_err, "residual_ik_to_tip_rot_rad": rot_err,
        }
        if self.p.tcp_mode == "launch_arg" and (pos_err > 1e-4 or rot_err > 1e-3):
            return Outcome(
                "TCP_MISMATCH",
                f"{self.p.ik_link} 不在探針針尖上（差 {pos_err * 1e3:.2f} mm / {rot_err:.4f} rad）。"
                f"請以 {self.p.tcp_launch_arg}:={self.tool.tcp_offset_arg()} 啟動（scripts/sim.sh --probe）",
                self.prepare_info["tcp"])
        # 獨立 URDF FK，用於直線度的密集檢查；先與 MoveIt FK 交叉比對
        self.chain = g.UrdfChain(self.io.robot_description(), self.p.base_frame, self.p.ik_link)
        t_urdf = self.chain.fk(dict(zip(self.p.joint_names, q)))
        e = g.tf_error(t_urdf, fk[self.p.ik_link])
        self.prepare_info["urdf_fk_vs_moveit"] = {"pos_m": e[0], "rot_rad": e[1]}
        if e[0] > 1e-6 or e[1] > 1e-6:
            return Outcome("SYSTEM_NOT_READY", f"獨立 URDF FK 與 MoveIt FK 不一致 {e}")
        return Outcome("OK", "ready", dict(self.prepare_info))

    def apply_scene(self):
        world, attached = self.io.scene_object_ids()
        self.io.apply_scene(sc.removal_diff(world, list(attached), self.p.base_frame))
        self.io.apply_scene(sc.addition_diff(self.scene, self.tool, self.p))
        pairs = [(self.scene.table_id, link) for link in self.p.mount_touch_links] if self.scene.table_id else []
        if self.tool.compliant_tip is not None and self.cfg["approach"].get("mode") == "contact":
            # 接觸模式：只放行彈簧針頭 ↔ PCB；探針本體、針管與其他物件照常檢查
            pairs.append((sc.PROBE_TIP_ID, self.scene.board.id))
        if pairs:
            ps = PlanningScene()
            ps.is_diff = True
            ps.robot_state.is_diff = True
            ps.allowed_collision_matrix = sc.acm_with_allowed(self.io.acm(), pairs)
            self.io.apply_scene(ps)
        self.log(f"[scene] 已套用場景 {self.scene.name}/{self.scene.variant}：{len(self.scene.objects)} 個物件 + 探針"
                 f"（附著於 {self.p.flange_link}），允許接觸 {pairs}")

    def check_scene(self):
        world, attached = self.io.scene_object_ids()
        missing = [o.id for o in self.scene.objects if o.id not in world]
        if attached.get(sc.PROBE_OBJECT_ID) != self.p.flange_link:
            missing.append(f"{sc.PROBE_OBJECT_ID}@{self.p.flange_link}")
        if self.tool.compliant_tip is not None and attached.get(sc.PROBE_TIP_ID) != self.p.flange_link:
            missing.append(f"{sc.PROBE_TIP_ID}@{self.p.flange_link}")
        extra = [w for w in world if w.startswith(sc.OBJECT_PREFIX) and w not in {o.id for o in self.scene.objects}]
        if extra:
            missing.append(f"多餘物件 {extra}（場景變體不一致，請重新套用）")
        return missing

    def publish_markers(self, point=None, targets=None, status=None):
        if status is not None:
            self.status = status
        self.io.marker_pub.publish(sc.markers(self.scene, self.p.base_frame, self.io.get_clock().now().to_msg(),
                                              point, targets, self.status, self.marker_sequence))

    # ============================================================ 規劃
    def _ik_retry(self, t_base_ik, seed, avoid):
        icfg = self.cfg.get("ik", {})
        last = None
        rng = np.random.default_rng(0)
        for k in range(int(icfg.get("attempts", 3))):
            s = seed if k == 0 else [v + rng.uniform(-0.5, 0.5) for v in seed]
            q, code = self.io.ik(t_base_ik, s, avoid, float(icfg.get("timeout", 0.1)))
            last = code
            if q is not None:
                return q, code
        return None, last

    def _tip_of(self, q):
        return self.chain.fk(dict(zip(self.p.joint_names, q))) @ self.t_ik_tip

    def _check_states(self, qs, label):
        """逐點碰撞檢查。回傳 (ok, 第一個無效點資訊)。"""
        for i, q in enumerate(qs):
            valid, contacts = self.io.state_validity(q)
            if not valid:
                return False, {"segment": label, "index": i, "contacts": contacts, "joints": _r(q, 4)}
        return True, None

    @staticmethod
    def _densify(qs, max_step):
        out = [qs[0]]
        for a, b in zip(qs[:-1], qs[1:]):
            n = max(1, int(math.ceil(max(abs(x - y) for x, y in zip(a, b)) / max_step)))
            for k in range(1, n + 1):
                out.append([x + (y - x) * k / n for x, y in zip(a, b)])
        return out

    def _validate_approach(self, qs, tg):
        v = self.cfg.get("validation", {})
        a = tg["hover"][:3, 3]
        b = tg["stop"][:3, 3]
        r_target = tg["stop"][:3, :3]
        max_dev = max_rot = 0.0
        n_interp = int(v.get("interpolation_samples", 10))
        for q0, q1 in zip(qs[:-1], qs[1:]):
            for s in np.linspace(0.0, 1.0, n_interp + 1):
                q = [x + s * (y - x) for x, y in zip(q0, q1)]
                t = self._tip_of(q)
                max_dev = max(max_dev, g.point_line_distance(t[:3, 3], a, b))
                max_rot = max(max_rot, g.rotation_error(t[:3, :3], r_target))
        steps = [max(abs(x - y) for x, y in zip(q0, q1)) for q0, q1 in zip(qs[:-1], qs[1:])]
        end = self._tip_of(qs[-1])
        start = self._tip_of(qs[0])
        m = {
            "waypoints": len(qs),
            "max_line_deviation_m": max_dev,
            "max_orientation_deviation_rad": max_rot,
            "max_joint_step_rad": max(steps) if steps else 0.0,
            "start_error_m": float(np.linalg.norm(start[:3, 3] - a)),
            "end_error_m": float(np.linalg.norm(end[:3, 3] - b)),
        }
        problems = []
        if max_dev > float(v.get("max_line_deviation", 5e-4)):
            problems.append(f"針尖偏離直線 {max_dev * 1e3:.3f} mm")
        if max_rot > float(v.get("max_orientation_deviation", 0.01)):
            problems.append(f"姿態偏差 {max_rot:.4f} rad")
        if m["max_joint_step_rad"] > float(v.get("max_joint_step", 0.05)):
            problems.append(f"關節跳變 {m['max_joint_step_rad']:.3f} rad")
        if m["end_error_m"] > float(v.get("max_endpoint_error", 5e-4)):
            problems.append(f"終點誤差 {m['end_error_m'] * 1e3:.3f} mm")
        return problems, m

    def _diagnose_partial(self, q_last, tg, ik_of):
        """直線路徑中斷：找出下一步為何不行（碰撞物件或運動學）。"""
        a = tg["hover"][:3, 3]
        b = tg["stop"][:3, 3]
        tip_last = self._tip_of(q_last)
        prog = g.progress_along(tip_last[:3, 3], a, b)
        step = float(self.cfg["approach"]["cartesian_step"])
        dist = float(np.linalg.norm(b - a))
        info = {"reached_fraction_geometric": _r(prog, 4),
                "tip_height_above_surface_m": _r(np.dot(tip_last[:3, 3] - tg["surface"], tg["normal"]), 5)}
        for k in range(1, 6):
            s = min(1.0, prog + k * step / dist)
            t_next = g.make_tf(tg["stop"][:3, :3], a + (b - a) * s)
            q_next, _ = self.io.ik(ik_of(t_next), q_last, False, 0.05)
            if q_next is None:
                continue
            if max(abs(x - y) for x, y in zip(q_next, q_last)) > 0.3:
                continue
            valid, contacts = self.io.state_validity(q_next)
            if not valid:
                info["blocked_at_height_m"] = _r(np.dot(t_next[:3, 3] - tg["surface"], tg["normal"]), 5)
                info["contacts"] = contacts
                return "APPROACH_BLOCKED", info
        info["note"] = "下一段直線位姿無 IK 解或關節跳變過大（非碰撞）"
        return "APPROACH_INCOMPLETE", info

    def _approach_path(self, q_hover, tg, ik_of):
        """直線接近：回傳 (RobotTrajectory 或 None, 關節路徑 qs, fraction, error_code, timing 資訊)。"""
        acfg = self.cfg["approach"]
        step = float(acfg["cartesian_step"])
        v_tcp = float(acfg.get("max_tcp_speed", 0.0) or 0.0)
        if self.cart_mode == "chunked":
            qs, fraction, code = self.io.cartesian_chunked(q_hover, ik_of(tg["hover"]), ik_of(tg["stop"]), step)
            if fraction < float(self.cfg.get("validation", {}).get("min_fraction", 0.999999)) or len(qs) < 2:
                return None, qs, fraction, code, {}
            tips = [self._tip_of(q)[:3, 3] for q in qs]
            vmax = [self.chain.vel_limits.get(j, 1.0) for j in self.p.joint_names]
            times, vels, info = tj.time_parameterize_line(
                qs, tips, v_tcp or 0.01, float(acfg.get("max_tcp_accel", 0.05)), vmax,
                float(acfg.get("velocity_scaling", 0.05)))
            info["timing"] = "client_trapezoid"
            return build_trajectory(self.p.joint_names, qs, times, vels), qs, fraction, code, info
        cart = self.io.cartesian(q_hover, [ik_of(tg["stop"])], step, float(acfg.get("velocity_scaling", 0.05)),
                                 float(acfg.get("acceleration_scaling", 0.05)))
        pts = cart.solution.joint_trajectory.points
        qs = trajectory_joints(cart.solution, self.p.joint_names) if pts else [q_hover]
        fraction = float(cart.fraction)
        info = {"timing": "server" if self.io.cartesian_scaling_mode == "server" else "client_retime"}
        if pts and v_tcp > 0:
            times = [duration_s(p.time_from_start) for p in pts]
            tips = [self._tip_of(q)[:3, 3] for q in qs]
            vmeas = tj.max_tcp_speed(times, tips)
            info["peak_tcp_speed_mps_before"] = vmeas
            if vmeas > v_tcp:
                retime_uniform(cart.solution, v_tcp / vmeas)
                info["retimed_for_tcp_speed"] = v_tcp / vmeas
            times = [duration_s(p.time_from_start) for p in pts]
            info["peak_tcp_speed_mps"] = tj.max_tcp_speed(times, tips)
        return (cart.solution if pts else None), qs, fraction, cart.error_code.val, info

    def plan_transfer(self, start, goal, label="transfer"):
        """自由空間關節移動：依序嘗試規劃器（Pilz PTP → OMPL），逐點 + 0.02 rad 內插碰撞檢查、終點誤差檢查。

        回傳 (RobotTrajectory 或 None, 使用的規劃器, 嘗試紀錄)。"""
        tcfg = self.cfg.get("transfer", {})
        tried = []
        for pl in tcfg.get("planners", [{"pipeline": "ompl", "planner_id": ""}]):
            resp = self.io.plan_joint_goal(start, goal, pl["pipeline"], pl.get("planner_id", ""),
                                           float(tcfg.get("velocity_scaling", 0.3)),
                                           float(tcfg.get("acceleration_scaling", 0.3)),
                                           float(tcfg.get("planning_time", 5.0)), int(tcfg.get("attempts", 5)))
            if resp.error_code.val != MoveItErrorCodes.SUCCESS:
                tried.append({"planner": pl, "error": error_name(resp.error_code.val)})
                continue
            tq = trajectory_joints(resp.trajectory, self.p.joint_names)
            end_err = max(abs(a - b) for a, b in zip(tq[-1], goal))
            ok, bad = self._check_states(self._densify(tq, 0.02), label)
            if not ok or end_err > 1e-3:
                tried.append({"planner": pl, "error": "軌跡碰撞" if not ok else f"終點誤差 {end_err:.4f} rad",
                              "invalid": bad})
                continue
            return resp.trajectory, pl, tried
        return None, None, tried

    def plan_point(self, point_name, start=None):
        """設定中的測點（含 KiCad 焊盤）→ plan_target。"""
        return self.plan_target(self.scene.test_point(point_name), start)

    def plan_target(self, tp, start=None):
        """規劃並驗證一個測點。start=None → 以目前關節角為起點；序列 dry-run 可傳入上一點的預接近姿態串接。"""
        point_name = tp.name
        err = validate_test_point(self.scene, tp)
        if err:
            return Outcome("CONFIG_INVALID", err), None
        acfg, tcfg = self.cfg["approach"], self.cfg.get("transfer", {})
        gap, dist = stop_offset(self.cfg), float(acfg["approach_distance"])
        t_tip_ik = g.inv_tf(self.t_ik_tip)

        def ik_of(t_tip):
            return t_tip @ t_tip_ik

        start = list(start) if start is not None else self.io.current_joints()
        valid, contacts = self.io.state_validity(start)
        if not valid:
            return Outcome("START_STATE_INVALID", f"起始狀態無效（碰撞：{contacts}），拒絕規劃", {"contacts": contacts}), None

        yaws = [float(y) for y in self.cfg.get("yaw_candidates_deg", [0, 90, 180, 270])]
        failures = []
        cands = []
        tg0 = None
        for yaw in yaws:
            tg = g.probe_targets(self.scene.t_base_pcb, tp.xyz, tp.normal, math.radians(yaw), gap, dist)
            tg0 = tg0 or tg
            q_stop, code = self._ik_retry(ik_of(tg["stop"]), start, avoid=False)
            if q_stop is None:
                failures.append({"yaw_deg": yaw, "code": "TARGET_UNREACHABLE",
                                 "reason": f"停止位姿 IK 無解（{error_name(code)}）"})
                continue
            q_hover, code = self._ik_retry(ik_of(tg["hover"]), q_stop, avoid=True)
            if q_hover is None:
                q_free, _ = self._ik_retry(ik_of(tg["hover"]), q_stop, avoid=False)
                if q_free is None:
                    failures.append({"yaw_deg": yaw, "code": "HOVER_UNREACHABLE",
                                     "reason": f"預接近位姿 IK 無解（{error_name(code)}）"})
                else:
                    _, c = self.io.state_validity(q_free)
                    failures.append({"yaw_deg": yaw, "code": "HOVER_IN_COLLISION",
                                     "reason": "預接近位姿的 IK 解全部碰撞", "contacts": c})
                continue
            jd = max(abs(a - b) for a, b in zip(q_hover, start))
            cands.append((jd, yaw, tg, q_hover))
        cands.sort(key=lambda c: c[0])

        for jd, yaw, tg, q_hover in cands:
            # ---- 直線接近（碰撞檢查開啟）
            approach, qs, fraction, ecode, timing = self._approach_path(q_hover, tg, ik_of)
            if fraction < float(self.cfg.get("validation", {}).get("min_fraction", 0.999999)) or approach is None \
                    or len(qs) < 2:
                q_last = qs[-1] if qs else q_hover
                code, info = self._diagnose_partial(q_last, tg, ik_of)
                info.update(fraction=_r(fraction, 4), error_code=error_name(ecode), cartesian_mode=self.cart_mode)
                failures.append({"yaw_deg": yaw, "code": code,
                                 "reason": f"compute_cartesian_path fraction={fraction:.3f}", **info})
                continue
            problems, metrics = self._validate_approach(qs, tg)
            if problems:
                failures.append({"yaw_deg": yaw, "code": "APPROACH_DEVIATION", "reason": "；".join(problems),
                                 **{k: _r(v) for k, v in metrics.items()}})
                continue
            ok, bad = self._check_states(qs, "approach")
            if not ok:
                failures.append({"yaw_deg": yaw, "code": "APPROACH_BLOCKED", "reason": "直線路徑上的狀態碰撞", **bad})
                continue
            # ---- 轉移：起點 → 預接近點
            transfer, used, tried = self.plan_transfer(start, q_hover)
            if transfer is None:
                failures.append({"yaw_deg": yaw, "code": "TRANSFER_PLAN_FAILED", "reason": "所有規劃器失敗",
                                 "tried": tried})
                continue
            segments = [("transfer", transfer), ("approach", approach), ("retract", reversed_trajectory(approach))]
            if tcfg.get("return_to_start", True):
                segments.append(("return", reversed_trajectory(transfer)))
            metrics.update({
                "yaw_deg": yaw,
                "transfer_planner": used,
                "transfer_points": len(transfer.joint_trajectory.points),
                "transfer_duration_s": _r(trajectory_duration(transfer), 3),
                "approach_duration_s": _r(trajectory_duration(approach), 3),
                "cartesian_fraction": fraction,
                "cartesian_mode": self.cart_mode,
                "approach_timing": {k: (_r(v, 6) if isinstance(v, float) else v) for k, v in timing.items()},
                "approach_mode": acfg.get("mode", "standoff"),
                "stop_offset_m": gap,
                "hover_height_m": _r(gap + dist, 6),
                "rejected_candidates": failures,
            })
            plan = ProbePlan(point_name, yaw, tg, start, q_hover, segments, metrics)
            msg = (f"{point_name}：yaw={yaw:.0f}°，轉移 {used['pipeline']}/{used.get('planner_id') or 'default'}，"
                   f"直線 {len(qs)} 點、偏差 {metrics['max_line_deviation_m'] * 1e3:.3f} mm")
            return Outcome("OK", msg, metrics), plan

        # ---- 全部候選失敗：回報走得最遠的失敗
        if not failures:
            return Outcome("CONFIG_INVALID", "沒有任何 yaw 候選"), None
        best = max(failures, key=lambda f: STAGE.get(f["code"], -1))
        tg = tg0
        reach = float(np.linalg.norm(tg["stop"][:3, 3])) if tg is not None else None
        details = {"point": point_name, "candidates": failures,
                   "stop_tip_xyz_m": _r(tg["stop"][:3, 3]) if tg is not None else None,
                   "distance_from_base_m": _r(reach, 4)}
        msg = f"{point_name}：{CODES[best['code']]} — {best['reason']}"
        if best.get("contacts"):
            msg += f"；接觸：{best['contacts']}"
        if best["code"] == "TARGET_UNREACHABLE" and reach is not None:
            msg += f"；針尖目標距底座原點 {reach:.3f} m"
        return Outcome(best["code"], msg, details), None

    # ============================================================ 執行
    def execute(self, plan):
        dwell = float(self.cfg["approach"].get("dwell_s", 0.0))
        seg_log = []
        measured = {}
        for name, traj in plan.segments:
            self.publish_markers(plan.point, plan.targets, f"RUN {plan.point}: {name}")
            t0 = time.monotonic()
            code = self.io.execute(traj)
            seg_log.append({"segment": name, "error_code": error_name(code),
                            "planned_s": _r(trajectory_duration(traj), 3), "wall_s": _r(time.monotonic() - t0, 3)})
            self.log(f"[exec] {name}: {error_name(code)}（{seg_log[-1]['wall_s']} s）")
            if code != MoveItErrorCodes.SUCCESS:
                self.publish_markers(plan.point, plan.targets, f"FAIL {plan.point}: {name}")
                return Outcome("EXECUTION_FAILED", f"{name} 執行失敗：{error_name(code)}", {"segments": seg_log})
            self.io.spin_for(0.2)
            q = self.io.current_joints()
            end = trajectory_joints(traj, self.p.joint_names)[-1]
            seg_log[-1]["joint_error_rad"] = max(abs(a - b) for a, b in zip(q, end))
            if name == "approach":
                tip = self.io.fk(q, [self.p.ik_link])[self.p.ik_link] @ self.t_ik_tip
                d = tip[:3, 3] - plan.targets["surface"]
                n = plan.targets["normal"]
                gap = float(np.dot(d, n))
                measured = {
                    "tip_gap_m": gap,     # 正值 = 板面上方間隙；負值 = 低於板面（彈簧針壓縮）
                    "gap_error_m": gap - stop_offset(self.cfg),
                    "lateral_error_m": float(np.linalg.norm(d - gap * n)),
                    "axis_error_rad": g.rotation_error(tip[:3, :3], plan.targets["stop"][:3, :3]),
                }
                if self.cfg["approach"].get("mode") == "contact":
                    measured["compression_m"] = max(0.0, -gap)
                self.log(f"[exec] 針尖距板面 {gap * 1e3:.3f} mm，橫向誤差 {measured['lateral_error_m'] * 1e3:.4f} mm")
                if self.on_stop is not None:
                    measured["on_stop"] = self.on_stop(q)
                self.publish_markers(plan.point, plan.targets, f"AT {plan.point}: gap {gap * 1e3:.2f} mm")
                if dwell > 0:
                    self.io.spin_for(dwell)
        q_end = self.io.current_joints()
        target_end = plan.start if any(n == "return" for n, _ in plan.segments) else plan.q_hover
        final_err = max(abs(a - b) for a, b in zip(q_end, target_end))
        self.publish_markers(plan.point, plan.targets,
                             f"OK {plan.point}: gap {measured.get('tip_gap_m', float('nan')) * 1e3:.2f} mm")
        return Outcome("OK", f"{plan.point} 接近 / 回撤完成", {"segments": seg_log, "at_stop": measured,
                                                         "final_joint_error_rad": final_err})
