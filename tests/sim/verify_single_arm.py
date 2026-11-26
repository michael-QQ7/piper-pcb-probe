#!/usr/bin/env python3
"""PiPER X 單臂虛擬驗證（MoveIt 2 + ros2_control mock_components/GenericSystem）。

前提：已啟動官方 demo
    ros2 launch agx_arm_moveit demo.launch.py arm_type:=piper_x effector_type:=none

驗證項目（全部只針對虛擬機械臂，不連接真機）：
  T1 系統健康：move_group / controller_manager / 控制器狀態 / 6 軸 joint_states
  T2 六軸關節運動：逐軸經 arm_controller/follow_joint_trajectory 正負擺動，檢查到位誤差
  T3 正運動學：MoveIt /compute_fk 與獨立 URDF 數值 FK（numpy）交叉比對
  T4 逆運動學：/compute_ik 求解後再以 FK 反算，檢查位姿誤差與成功率
  T5 關節空間規劃：/plan_kinematic_path joint goal
  T6 笛卡兒位姿規劃：/plan_kinematic_path pose goal
  T7 虛擬軌跡執行：/execute_trajectory 執行 T6 軌跡，以 joint_states 與 TF 檢查末端位姿
  T8 Plan & Execute：/move_action（等同 RViz 按鈕）回到 home
  T9 直線（Cartesian）路徑：/compute_cartesian_path 垂直下降 3 cm 並執行（未來探針下壓的前置）

結果輸出：終端摘要 + JSON 報告（--report 路徑）。任一必要項目失敗則 exit code 1。
"""

import argparse
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import (
    GetCartesianPath,
    GetMotionPlan,
    GetPositionFK,
    GetPositionIK,
)
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
GROUP = "arm"
BASE_FRAME = "base_link"
TIP_LINK = "tcp_link"
# 「準備」姿態：手臂抬起，遠離底座，便於逐軸擺動（均在 URDF 限位內）
READY = [0.0, 1.0, -1.0, 0.0, 0.0, 0.0]
# 官方 README 範例中的一個關節組態，作為規劃目標
GOAL_JOINTS = [0.2, 0.8, -0.8, 0.0, -0.4, 0.0]
GOAL_POSE_JOINTS = [-0.3, 1.2, -1.1, 0.3, 0.4, 0.5]


# ---------------------------------------------------------------------------
# 數學工具：獨立於 MoveIt 的 URDF 正運動學
# ---------------------------------------------------------------------------
def rpy_to_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx  # URDF 慣例：固定軸 X-Y-Z


def axis_angle(axis, angle):
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def homogeneous(rot, trans):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = trans
    return t


def quat_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_error(r1, r2):
    c = (np.trace(r1.T @ r2) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def pose_to_matrix(pose: Pose):
    return homogeneous(
        quat_to_matrix([pose.orientation.x, pose.orientation.y,
                        pose.orientation.z, pose.orientation.w]),
        [pose.position.x, pose.position.y, pose.position.z],
    )


class UrdfChain:
    """解析 URDF，計算 base→tip 的齊次變換（僅 revolute / fixed / continuous / prismatic）。"""

    def __init__(self, urdf_xml: str, base: str, tip: str):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        self.limits = {}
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
            by_child[child] = {
                "name": j.get("name"), "type": j.get("type"),
                "parent": j.find("parent").get("link"),
                "origin": homogeneous(rpy_to_matrix(*rpy), xyz), "axis": axis,
            }
        chain = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"URDF 中找不到從 {tip} 到 {base} 的鏈")
            chain.append(by_child[link])
            link = by_child[link]["parent"]
        self.chain = list(reversed(chain))

    def fk(self, q: dict):
        t = np.eye(4)
        for j in self.chain:
            t = t @ j["origin"]
            if j["type"] in ("revolute", "continuous"):
                t = t @ homogeneous(axis_angle(j["axis"], q[j["name"]]), [0, 0, 0])
            elif j["type"] == "prismatic":
                t = t @ homogeneous(np.eye(3), np.asarray(j["axis"]) * q[j["name"]])
        return t


# ---------------------------------------------------------------------------
@dataclass
class Result:
    name: str
    passed: bool
    detail: dict = field(default_factory=dict)


class Verifier(Node):
    def __init__(self, args):
        super().__init__("piper_sim_verifier")
        self.args = args
        self.latest_js = None
        self.create_subscription(JointState, args.joint_state_topic, self._on_js, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.fk_cli = self.create_client(GetPositionFK, "/compute_fk")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        self.plan_cli = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.cart_cli = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.lc_cli = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.fjt = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.exec_ac = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.move_ac = ActionClient(self, MoveGroup, "/move_action")
        self.results = []
        self.urdf = None

    # ----------------------------------------------------------------- 工具
    def _on_js(self, msg):
        self.latest_js = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service {client.srv_name} 不可用")
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise RuntimeError(f"service {client.srv_name} 逾時")
        return fut.result()

    def send_action(self, client, goal, timeout=60.0):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f"action {client._action_name} 不可用")
        gfut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, gfut, timeout_sec=10.0)
        handle = gfut.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f"action {client._action_name} goal 被拒絕")
        rfut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=timeout)
        if not rfut.done():
            raise RuntimeError(f"action {client._action_name} 逾時")
        return rfut.result().result

    def current_joints(self):
        self.latest_js = None
        deadline = time.monotonic() + 5.0
        while self.latest_js is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.latest_js is None:
            raise RuntimeError(f"{self.args.joint_state_topic} 沒有資料")
        m = dict(zip(self.latest_js.name, self.latest_js.position))
        return [m[j] for j in ARM_JOINTS]

    def robot_state(self, joints):
        rs = RobotState()
        rs.joint_state.name = list(ARM_JOINTS)
        rs.joint_state.position = [float(v) for v in joints]
        return rs

    def move_joints_direct(self, target, seconds=1.5):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in target]
        pt.velocities = [0.0] * 6
        pt.time_from_start = DurationMsg(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        goal.trajectory.points = [pt]
        res = self.send_action(self.fjt, goal, timeout=seconds + 15)
        self.spin_for(0.3)
        actual = self.current_joints()
        return res.error_code, actual

    def fk(self, joints, link=TIP_LINK):
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [link]
        req.robot_state = self.robot_state(joints)
        res = self.call(self.fk_cli, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"compute_fk 失敗 code={res.error_code.val}")
        return res.pose_stamped[0].pose

    def ik(self, pose, seed, timeout=0.2, avoid_collisions=False):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP
        req.ik_request.robot_state = self.robot_state(seed)
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.ik_link_name = TIP_LINK
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = BASE_FRAME
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.timeout = DurationMsg(sec=0, nanosec=int(timeout * 1e9))
        res = self.call(self.ik_cli, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        m = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [m[j] for j in ARM_JOINTS]

    def joint_goal(self, joints, tol=1e-3):
        c = Constraints()
        for n, v in zip(ARM_JOINTS, joints):
            jc = JointConstraint()
            jc.joint_name = n
            jc.position = float(v)
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return c

    def pose_goal(self, pose, pos_tol=5e-4, rot_tol=5e-3):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = BASE_FRAME
        pc.link_name = TIP_LINK
        sp = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])
        pc.constraint_region.primitives.append(sp)
        center = Pose()
        center.position = pose.position
        center.orientation.w = 1.0
        pc.constraint_region.primitive_poses.append(center)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = BASE_FRAME
        oc.link_name = TIP_LINK
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = rot_tol
        oc.absolute_y_axis_tolerance = rot_tol
        oc.absolute_z_axis_tolerance = rot_tol
        oc.weight = 1.0
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        return c

    def motion_request(self, goal_constraints):
        from moveit_msgs.msg import MotionPlanRequest
        req = MotionPlanRequest()
        req.group_name = GROUP
        req.start_state.is_diff = True
        req.goal_constraints = [goal_constraints]
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5
        req.workspace_parameters.header.frame_id = BASE_FRAME
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -1.5
        req.workspace_parameters.min_corner.z = -0.5
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 1.5
        req.workspace_parameters.max_corner.z = 1.5
        return req

    def plan(self, goal_constraints):
        req = GetMotionPlan.Request()
        req.motion_plan_request = self.motion_request(goal_constraints)
        res = self.call(self.plan_cli, req, timeout=30.0)
        return res.motion_plan_response

    def tf_tip(self):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                t = self.tf_buffer.lookup_transform(BASE_FRAME, TIP_LINK, Time())
                tr, q = t.transform.translation, t.transform.rotation
                return homogeneous(quat_to_matrix([q.x, q.y, q.z, q.w]), [tr.x, tr.y, tr.z])
            except Exception:  # noqa: BLE001
                continue
        raise RuntimeError("TF base_link→tcp_link 不可用")

    def record(self, name, passed, **detail):
        self.results.append(Result(name, bool(passed), detail))
        flag = "PASS" if passed else "FAIL"
        print(f"[{flag}] {name}  {json.dumps(detail, ensure_ascii=False, default=float)}", flush=True)

    def fetch_urdf(self):
        for node in ("/move_group", "/robot_state_publisher"):
            cli = self.create_client(GetParameters, f"{node}/get_parameters")
            if not cli.wait_for_service(timeout_sec=5.0):
                continue
            req = GetParameters.Request(names=["robot_description"])
            res = self.call(cli, req)
            if res.values and res.values[0].string_value:
                return res.values[0].string_value
        raise RuntimeError("無法取得 robot_description")

    # ----------------------------------------------------------------- 測試
    def t1_health(self):
        names = {n for n, _ in self.get_node_names_and_namespaces()}
        deadline = time.monotonic() + self.args.wait
        need = {"move_group", "controller_manager", "robot_state_publisher"}
        while not need <= names and time.monotonic() < deadline:
            self.spin_for(0.5)
            names = {n for n, _ in self.get_node_names_and_namespaces()}
        # 控制器由 spawner 在 controller_manager 啟動後才載入；節點出現時可能還是空清單，
        # 因此在 --wait 期限內輪詢到 arm_controller / joint_state_broadcaster 皆 active（第二階段修正的競態）
        while True:
            res = self.call(self.lc_cli, ListControllers.Request(), timeout=self.args.wait)
            states = {c.name: c.state for c in res.controller}
            ready = states.get("arm_controller") == "active" and states.get("joint_state_broadcaster") == "active"
            if ready or time.monotonic() > deadline:
                break
            self.spin_for(0.5)
        js = self.current_joints()
        ok = need <= names and states.get("arm_controller") == "active" \
            and states.get("joint_state_broadcaster") == "active" and len(js) == 6
        self.record("T1 系統健康", ok, nodes=sorted(need & names), controllers=states,
                    joint_states=[round(v, 4) for v in js])
        return ok

    def t2_joint_motion(self):
        tol = self.args.joint_tol
        code, actual = self.move_joints_direct(READY, seconds=2.0)
        per_joint = {}
        ok_all = code == 0 and max(abs(a - b) for a, b in zip(actual, READY)) < tol
        for i, name in enumerate(ARM_JOINTS):
            lo, hi = self.urdf.limits[name]
            errs = []
            for delta in (+0.4, -0.4):
                tgt = list(READY)
                tgt[i] = min(max(READY[i] + delta, lo + 0.05), hi - 0.05)
                code, actual = self.move_joints_direct(tgt, seconds=1.0)
                errs.append(max(abs(a - b) for a, b in zip(actual, tgt)))
                ok_all &= code == 0
            code, actual = self.move_joints_direct(READY, seconds=1.0)
            ok_all &= code == 0
            per_joint[name] = {"limits": [round(lo, 4), round(hi, 4)], "max_err_rad": max(errs)}
            ok_all &= max(errs) < tol
        self.record("T2 六軸關節運動（arm_controller）", ok_all, tolerance_rad=tol, per_joint=per_joint)
        return ok_all

    def t3_fk(self, samples):
        pos_errs, rot_errs = [], []
        for q in samples:
            mv = pose_to_matrix(self.fk(q))
            ref = self.urdf.fk(dict(zip(ARM_JOINTS, q)))
            pos_errs.append(float(np.linalg.norm(mv[:3, 3] - ref[:3, 3])))
            rot_errs.append(rotation_error(mv[:3, :3], ref[:3, :3]))
        home = pose_to_matrix(self.fk([0.0] * 6))
        ok = max(pos_errs) < 1e-6 and max(rot_errs) < 1e-6
        self.record("T3 正運動學 MoveIt FK vs 獨立 URDF FK", ok, samples=len(samples),
                    max_pos_err_m=max(pos_errs), max_rot_err_rad=max(rot_errs),
                    home_tcp_xyz_m=[round(v, 5) for v in home[:3, 3]])
        return ok

    def t4_ik(self, samples, rng):
        n_ok, pos_errs, rot_errs = 0, [], []
        for q in samples:
            target = self.fk(q)
            seed = [v + rng.uniform(-0.3, 0.3) for v in q]
            seed = [min(max(s, self.urdf.limits[n][0]), self.urdf.limits[n][1])
                    for s, n in zip(seed, ARM_JOINTS)]
            sol = self.ik(target, seed)
            if sol is None:
                continue
            reached = pose_to_matrix(self.fk(sol))
            tm = pose_to_matrix(target)
            pe = float(np.linalg.norm(reached[:3, 3] - tm[:3, 3]))
            re = rotation_error(reached[:3, :3], tm[:3, :3])
            pos_errs.append(pe)
            rot_errs.append(re)
            if pe < 1e-4 and re < 1e-3:
                n_ok += 1
        rate = n_ok / len(samples)
        ok = rate >= self.args.ik_min_rate
        self.record("T4 逆運動學 KDL IK 往返", ok, samples=len(samples), success_rate=rate,
                    required_rate=self.args.ik_min_rate,
                    max_pos_err_m=max(pos_errs) if pos_errs else None,
                    max_rot_err_rad=max(rot_errs) if rot_errs else None)
        return ok

    def t5_plan_joint(self):
        self.move_joints_direct(READY, seconds=1.5)
        resp = self.plan(self.joint_goal(GOAL_JOINTS))
        ok = resp.error_code.val == MoveItErrorCodes.SUCCESS
        detail = {"error_code": resp.error_code.val, "planning_time_s": resp.planning_time}
        if ok:
            pts = resp.trajectory.joint_trajectory.points
            last = list(pts[-1].positions)
            err = max(abs(a - b) for a, b in zip(last, GOAL_JOINTS))
            dur = pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9
            detail.update(points=len(pts), duration_s=round(dur, 3), final_err_rad=err)
            ok = len(pts) > 1 and err < 2e-3 and dur > 0
        self.record("T5 關節空間規劃（OMPL）", ok, **detail)
        return ok

    def t6_t7_pose_plan_execute(self):
        goal_pose = self.fk(GOAL_POSE_JOINTS)
        resp = self.plan(self.pose_goal(goal_pose))
        ok6 = resp.error_code.val == MoveItErrorCodes.SUCCESS
        detail = {"error_code": resp.error_code.val, "planning_time_s": resp.planning_time,
                  "goal_xyz_m": [round(goal_pose.position.x, 4), round(goal_pose.position.y, 4),
                                 round(goal_pose.position.z, 4)]}
        if ok6:
            pts = resp.trajectory.joint_trajectory.points
            detail["points"] = len(pts)
            ok6 = len(pts) > 1
        self.record("T6 笛卡兒位姿目標規劃", ok6, **detail)
        if not ok6:
            self.record("T7 虛擬軌跡執行（execute_trajectory）", False, reason="T6 失敗，跳過")
            return False, False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = resp.trajectory
        t0 = time.monotonic()
        res = self.send_action(self.exec_ac, goal, timeout=60.0)
        elapsed = time.monotonic() - t0
        self.spin_for(0.5)
        tf = self.tf_tip()
        gm = pose_to_matrix(goal_pose)
        pe = float(np.linalg.norm(tf[:3, 3] - gm[:3, 3]))
        re = rotation_error(tf[:3, :3], gm[:3, :3])
        js = self.current_joints()
        last = list(resp.trajectory.joint_trajectory.points[-1].positions)
        je = max(abs(a - b) for a, b in zip(js, last))
        ok7 = res.error_code.val == MoveItErrorCodes.SUCCESS and pe < 1e-3 and re < 1e-2 and je < self.args.joint_tol
        self.record("T7 虛擬軌跡執行（execute_trajectory）", ok7, error_code=res.error_code.val,
                    exec_time_s=round(elapsed, 2), tcp_pos_err_m=pe, tcp_rot_err_rad=re,
                    joint_err_rad=je)
        return ok6, ok7

    def t8_move_group_home(self):
        from moveit_msgs.msg import PlanningOptions
        goal = MoveGroup.Goal()
        goal.request = self.motion_request(self.joint_goal(READY))
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        res = self.send_action(self.move_ac, goal, timeout=60.0)
        self.spin_for(0.5)
        js = self.current_joints()
        err = max(abs(a - b) for a, b in zip(js, READY))
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS and err < self.args.joint_tol
        self.record("T8 Plan & Execute（move_action）", ok, error_code=res.error_code.val,
                    final_err_rad=err, target=READY)
        return ok

    def t9_cartesian(self):
        start = self.current_joints()
        p0 = self.fk(start)
        wp = Pose()
        wp.position.x, wp.position.y = p0.position.x, p0.position.y
        wp.position.z = p0.position.z - 0.03
        wp.orientation = p0.orientation
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.start_state.is_diff = True
        req.group_name = GROUP
        req.link_name = TIP_LINK
        req.waypoints = [wp]
        req.max_step = 0.002
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        # 探針下壓情境：低速（10%），TOTG 以 0.1 s 重新取樣，點數隨時長增加
        # 舊版 moveit_msgs（humble 2.2.1，雲端 moveit/moveit2:humble-release 映像）沒有這兩個欄位：
        # 伺服器以全速時間參數化，這裡改為客戶端等比放慢（t/s、v·s、a·s²），判定條件不變
        scale = 0.1
        server_scaling = hasattr(req, "max_velocity_scaling_factor")
        if server_scaling:
            req.max_velocity_scaling_factor = scale
            req.max_acceleration_scaling_factor = scale
        res = self.call(self.cart_cli, req, timeout=20.0)
        pts = res.solution.joint_trajectory.points
        if not server_scaling:
            for pt in pts:
                t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / scale
                pt.time_from_start.sec = int(t)
                pt.time_from_start.nanosec = min(int(round((t - int(t)) * 1e9)), 999_999_999)
                pt.velocities = [v * scale for v in pt.velocities]
                pt.accelerations = [a * scale * scale for a in pt.accelerations]
        dur = (pts[-1].time_from_start.sec + pts[-1].time_from_start.nanosec * 1e-9) if pts else 0.0
        detail = {"fraction": res.fraction, "error_code": res.error_code.val,
                  "points": len(pts), "duration_s": round(dur, 3),
                  "velocity_scaling": "server" if server_scaling else "client_retime"}
        ok = res.fraction > 0.99
        if ok:
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = res.solution
            er = self.send_action(self.exec_ac, goal, timeout=60.0)
            self.spin_for(0.5)
            tf = self.tf_tip()
            pe = float(np.linalg.norm(tf[:3, 3] - np.array([wp.position.x, wp.position.y, wp.position.z])))
            # 直線度：軌跡點本身，以及相鄰點之間關節空間線性內插（近似控制器內插）的 TCP 偏離直線距離
            a = np.array([p0.position.x, p0.position.y, p0.position.z])
            b = np.array([wp.position.x, wp.position.y, wp.position.z])

            def line_dev(q):
                p = self.urdf.fk(dict(zip(ARM_JOINTS, q)))[:3, 3]
                return float(np.linalg.norm(np.cross(b - a, a - p)) / np.linalg.norm(b - a))

            names = list(res.solution.joint_trajectory.joint_names)
            qs = [[dict(zip(names, pt.positions))[j] for j in ARM_JOINTS] for pt in pts]
            dev_pts = max(line_dev(q) for q in qs)
            dev_interp = dev_pts
            for q0, q1 in zip(qs[:-1], qs[1:]):
                for s_ in np.linspace(0.0, 1.0, 21)[1:-1]:
                    dev_interp = max(dev_interp, line_dev([x0 + s_ * (x1 - x0) for x0, x1 in zip(q0, q1)]))
            detail.update(exec_error_code=er.error_code.val, final_pos_err_m=pe,
                          max_line_dev_at_points_m=dev_pts, max_line_dev_interpolated_m=dev_interp)
            dev = dev_interp
            ok = er.error_code.val == MoveItErrorCodes.SUCCESS and pe < 1e-3 and dev < 1e-3
        self.record("T9 直線路徑 Δz=-30mm（compute_cartesian_path）", ok, **detail)
        return ok

    def run(self):
        rng = np.random.default_rng(self.args.seed)
        t_start = time.monotonic()
        try:
            self.t1_health()
            self.urdf = UrdfChain(self.fetch_urdf(), BASE_FRAME, TIP_LINK)
            samples = []
            for _ in range(self.args.samples):
                q = []
                for n in ARM_JOINTS:
                    lo, hi = self.urdf.limits[n]
                    q.append(float(rng.uniform(lo + 0.1, hi - 0.1)))
                samples.append(q)
            self.t2_joint_motion()
            self.t3_fk(samples)
            self.t4_ik(samples, rng)
            self.t5_plan_joint()
            self.t6_t7_pose_plan_execute()
            self.t8_move_group_home()
            self.t9_cartesian()
            self.move_joints_direct(READY, seconds=1.5)
        except Exception as exc:  # noqa: BLE001
            self.record("執行例外", False, error=repr(exc))
        total = time.monotonic() - t_start
        passed = all(r.passed for r in self.results)
        report = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "arm_type": self.args.arm_type,
            "virtual_only": True,
            "seed": self.args.seed,
            "duration_s": round(total, 1),
            "passed": passed,
            "results": [{"name": r.name, "passed": r.passed, "detail": r.detail} for r in self.results],
        }
        if self.args.report:
            os.makedirs(os.path.dirname(self.args.report) or ".", exist_ok=True)
            with open(self.args.report, "w", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2, default=float)
        n_pass = sum(r.passed for r in self.results)
        print(f"\n==== 結果：{n_pass}/{len(self.results)} 通過，耗時 {total:.1f}s ====", flush=True)
        return passed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm-type", default="piper_x")
    ap.add_argument("--joint-state-topic", default="/control/joint_states")
    ap.add_argument("--samples", type=int, default=30, help="FK/IK 隨機樣本數")
    ap.add_argument("--seed", type=int, default=20261126)
    ap.add_argument("--joint-tol", type=float, default=2e-3, help="到位容差 (rad)")
    ap.add_argument("--ik-min-rate", type=float, default=0.9, help="IK 最低成功率")
    ap.add_argument("--wait", type=float, default=60.0, help="等待系統就緒秒數")
    ap.add_argument("--report", default="")
    args = ap.parse_args()
    rclpy.init()
    node = Verifier(args)
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
