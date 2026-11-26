"""MoveIt 2 / ros2_control 公開介面的同步包裝（rclpy，單執行緒）。

只使用 move_group 的標準服務與 action，與機型無關：
  /compute_fk /compute_ik /plan_kinematic_path /compute_cartesian_path /check_state_validity
  /get_planning_scene /apply_planning_scene /execute_trajectory
以及機型設定中指定的 controller_manager list_controllers 服務與 joint_states topic。
"""

import time

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetMotionPlan,
    GetPlanningScene,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray

from .scene import matrix_to_pose, pose_to_matrix

ERROR_NAMES = {}
for _k in dir(MoveItErrorCodes):
    if _k.isupper():
        _v = getattr(MoveItErrorCodes, _k)
        if isinstance(_v, int):
            ERROR_NAMES.setdefault(_v, _k)


def error_name(code):
    return ERROR_NAMES.get(code, str(code))


def duration_s(d):
    return d.sec + d.nanosec * 1e-9


def duration_msg(s):
    sec = int(s)
    ns = int(round((s - sec) * 1e9))
    if ns >= 1_000_000_000:
        sec, ns = sec + 1, ns - 1_000_000_000
    return DurationMsg(sec=sec, nanosec=ns)


def retime_uniform(robot_trajectory, scale):
    """把時間參數化軌跡等比放慢：t' = t / s，v' = v · s，a' = a · s²（0 < s ≤ 1）。

    用於舊版 moveit_msgs（GetCartesianPath 沒有 max_velocity_scaling_factor 欄位，例如 humble 2.2.1）：
    伺服器以全速時間參數化，客戶端再等比放慢。加速度實際比例為 s²，比要求的更保守。
    """
    s = float(scale)
    if not 0.0 < s <= 1.0:
        raise ValueError(f"scale 必須在 (0, 1]，實際 {s}")
    for p in robot_trajectory.joint_trajectory.points:
        p.time_from_start = duration_msg(duration_s(p.time_from_start) / s)
        p.velocities = [float(v) * s for v in p.velocities]
        p.accelerations = [float(a) * s * s for a in p.accelerations]
    return robot_trajectory


class MoveItIO(Node):
    def __init__(self, profile, node_name="pcb_probe_task"):
        super().__init__(node_name)
        self.p = profile
        self.latest_js = None
        self.create_subscription(JointState, profile.joint_state_topic, self._on_js, 10)
        self.fk_cli = self.create_client(GetPositionFK, "/compute_fk")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        self.plan_cli = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.cart_cli = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.valid_cli = self.create_client(GetStateValidity, "/check_state_validity")
        self.get_scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.apply_scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.lc_cli = self.create_client(ListControllers, profile.controller_list_service)
        hw_srv = profile.controller_list_service.rsplit("/", 1)[0] + "/list_hardware_components"
        self.hw_cli = self.create_client(ListHardwareComponents, hw_srv)
        self.exec_ac = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "/pcb_probe/markers", qos)
        self.exec_count = 0  # 已送出的 ExecuteTrajectory goal 數（驗收用：拒絕時必須為 0）
        self.cartesian_scaling_mode = ""  # server：伺服器套用速度比例；client_retime：舊版 moveit_msgs，客戶端放慢

    # ------------------------------------------------------------ 基本
    def _on_js(self, msg):
        self.latest_js = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"服務 {client.srv_name} 不可用")
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise RuntimeError(f"服務 {client.srv_name} 逾時")
        return fut.result()

    def wait_ready(self, timeout=60.0):
        """等待 move_group 服務、控制器 active、joint_states 有資料。回傳 (ok, 訊息)。"""
        deadline = time.monotonic() + timeout
        clients = [self.fk_cli, self.ik_cli, self.plan_cli, self.cart_cli, self.valid_cli,
                   self.get_scene_cli, self.apply_scene_cli, self.lc_cli]
        for c in clients:
            while not c.wait_for_service(timeout_sec=0.5):
                if time.monotonic() > deadline:
                    return False, f"服務 {c.srv_name} 不可用（move_group / controller_manager 未啟動？）"
        while not self.exec_ac.wait_for_server(timeout_sec=0.5):
            if time.monotonic() > deadline:
                return False, "action /execute_trajectory 不可用"
        while True:
            states = self.controller_states()
            missing = [c for c in self.p.required_controllers if states.get(c) != "active"]
            if not missing:
                break
            if time.monotonic() > deadline:
                return False, f"控制器未啟動：{missing}（目前 {states}）"
            self.spin_for(0.5)
        try:
            self.current_joints(timeout=max(1.0, deadline - time.monotonic()))
        except RuntimeError as exc:
            return False, str(exc)
        return True, "ok"

    def hardware_components(self, timeout=5.0):
        """ros2_control 硬體元件：[{name, type, plugin, state}]。服務不可用 → RuntimeError（安全檢查視為無法確認）。"""
        if not self.hw_cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"服務 {self.hw_cli.srv_name} 不可用，無法確認硬體是否為模擬")
        res = self.call(self.hw_cli, ListHardwareComponents.Request())
        out = []
        for c in res.component:
            plugin = getattr(c, "plugin_name", "") or getattr(c, "class_type", "")
            out.append({"name": c.name, "type": c.type, "plugin": plugin, "state": c.state.label})
        return out

    def controller_states(self):
        res = self.call(self.lc_cli, ListControllers.Request())
        return {c.name: c.state for c in res.controller}

    def current_joints(self, timeout=5.0):
        self.latest_js = None
        deadline = time.monotonic() + timeout
        while self.latest_js is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.latest_js is None:
            raise RuntimeError(f"{self.p.joint_state_topic} 沒有資料")
        m = dict(zip(self.latest_js.name, self.latest_js.position))
        missing = [j for j in self.p.joint_names if j not in m]
        if missing:
            raise RuntimeError(f"joint_states 缺少關節 {missing}")
        return [float(m[j]) for j in self.p.joint_names]

    def robot_state(self, joints, diff=False):
        rs = RobotState()
        rs.is_diff = diff
        rs.joint_state.name = list(self.p.joint_names)
        rs.joint_state.position = [float(v) for v in joints]
        return rs

    def robot_description(self):
        for node in ("/move_group", "/robot_state_publisher"):
            cli = self.create_client(GetParameters, f"{node}/get_parameters")
            if not cli.wait_for_service(timeout_sec=5.0):
                continue
            res = self.call(cli, GetParameters.Request(names=["robot_description"]))
            if res.values and res.values[0].string_value:
                return res.values[0].string_value
        raise RuntimeError("無法取得 robot_description")

    # ------------------------------------------------------------ 運動學
    def fk(self, joints, links):
        req = GetPositionFK.Request()
        req.header.frame_id = self.p.base_frame
        req.fk_link_names = list(links)
        req.robot_state = self.robot_state(joints)
        res = self.call(self.fk_cli, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"compute_fk 失敗：{error_name(res.error_code.val)}")
        return {n: pose_to_matrix(ps.pose) for n, ps in zip(res.fk_link_names, res.pose_stamped)}

    def ik(self, t_base_ik, seed, avoid_collisions, timeout=0.1):
        """回傳 (joints 或 None, error_code)。"""
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.p.planning_group
        # 種子狀態用 diff：保留場景中的附著物件（探針），否則碰撞檢查會少掉探針
        req.ik_request.robot_state = self.robot_state(seed, diff=True)
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.ik_link_name = self.p.ik_link
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = self.p.base_frame
        req.ik_request.pose_stamped.pose = matrix_to_pose(t_base_ik)
        req.ik_request.timeout = duration_msg(timeout)
        res = self.call(self.ik_cli, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, res.error_code.val
        m = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [float(m[j]) for j in self.p.joint_names], res.error_code.val

    def state_validity(self, joints):
        """回傳 (valid, [(body1, body2, depth), ...])，含附著探針與世界物件。"""
        req = GetStateValidity.Request()
        req.robot_state = self.robot_state(joints, diff=True)
        req.group_name = self.p.planning_group
        res = self.call(self.valid_cli, req)
        contacts = sorted({(c.contact_body_1, c.contact_body_2) for c in res.contacts})
        return res.valid, [list(c) for c in contacts]

    # ------------------------------------------------------------ 規劃
    def plan_joint_goal(self, start, goal, pipeline, planner_id, vel, acc, planning_time, attempts, tol=1e-4):
        req = MotionPlanRequest()
        req.group_name = self.p.planning_group
        req.pipeline_id = pipeline
        req.planner_id = planner_id
        req.start_state = self.robot_state(start, diff=True)
        c = Constraints()
        for n, v in zip(self.p.joint_names, goal):
            jc = JointConstraint(joint_name=n, position=float(v), tolerance_above=tol,
                                 tolerance_below=tol, weight=1.0)
            c.joint_constraints.append(jc)
        req.goal_constraints = [c]
        req.num_planning_attempts = attempts
        req.allowed_planning_time = planning_time
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = acc
        req.workspace_parameters.header.frame_id = self.p.base_frame
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -1.5
        req.workspace_parameters.min_corner.z = -0.5
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 1.5
        req.workspace_parameters.max_corner.z = 1.5
        res = self.call(self.plan_cli, GetMotionPlan.Request(motion_plan_request=req), timeout=planning_time + 20)
        return res.motion_plan_response

    def cartesian(self, start, waypoints_base_ik, step, vel, acc):
        req = GetCartesianPath.Request()
        req.header.frame_id = self.p.base_frame
        req.start_state = self.robot_state(start, diff=True)
        req.group_name = self.p.planning_group
        req.link_name = self.p.ik_link
        req.waypoints = [matrix_to_pose(t) for t in waypoints_base_ik]
        req.max_step = step
        req.jump_threshold = 0.0      # 由任務自行檢查關節跳變，以便輸出明確原因
        req.avoid_collisions = True   # 碰撞檢查保持開啟
        # 新版 moveit_msgs（Mac 容器實測）由伺服器套用速度比例；舊版（2.2.1）沒有這兩個欄位 → 客戶端等比放慢
        server_scaling = hasattr(req, "max_velocity_scaling_factor")
        if server_scaling:
            req.max_velocity_scaling_factor = vel
            req.max_acceleration_scaling_factor = acc
        res = self.call(self.cart_cli, req, timeout=30.0)
        if not server_scaling and res.solution.joint_trajectory.points:
            retime_uniform(res.solution, vel)
        self.cartesian_scaling_mode = "server" if server_scaling else "client_retime"
        return res

    @staticmethod
    def supports_cartesian_scaling():
        """新版 moveit_msgs 的 GetCartesianPath 有 max_velocity_scaling_factor（伺服器端以低速參數化）。"""
        return hasattr(GetCartesianPath.Request(), "max_velocity_scaling_factor")

    def cartesian_chunked(self, start, t_from_ik, t_to_ik, step, sub_step=None):
        """把直線拆成約 step 長的小段，逐段呼叫 compute_cartesian_path（碰撞檢查開啟，起點 = 上一段終點）。

        回傳 (關節路徑 [start, q1, …], fraction, 最後一次的 error_code)。每段只取終點，所以輸出密度 = step，
        不受伺服器時間參數化 / 重新取樣影響（舊版 moveit_msgs 以全速參數化，TOTG 會把 40 mm 壓成 ~5 點）。
        """
        a, b = t_from_ik[:3, 3], t_to_ik[:3, 3]
        dist = float(((b - a) ** 2).sum() ** 0.5)
        n = max(1, int(-(-dist // step)))
        sub = sub_step or step / 4.0
        qs = [list(start)]
        code = MoveItErrorCodes.SUCCESS
        for i in range(1, n + 1):
            t = t_to_ik.copy()
            t[:3, 3] = a + (b - a) * (i / n)
            req = GetCartesianPath.Request()
            req.header.frame_id = self.p.base_frame
            req.start_state = self.robot_state(qs[-1], diff=True)
            req.group_name = self.p.planning_group
            req.link_name = self.p.ik_link
            req.waypoints = [matrix_to_pose(t)]
            req.max_step = sub
            req.jump_threshold = 0.0
            req.avoid_collisions = True
            res = self.call(self.cart_cli, req, timeout=10.0)
            code = res.error_code.val
            pts = res.solution.joint_trajectory.points
            if res.fraction < 0.999999 or not pts:
                if pts and res.fraction > 0:
                    names = list(res.solution.joint_trajectory.joint_names)
                    qs.append([float(dict(zip(names, pts[-1].positions))[j]) for j in self.p.joint_names])
                return qs, (i - 1 + float(res.fraction)) / n, code
            names = list(res.solution.joint_trajectory.joint_names)
            qs.append([float(dict(zip(names, pts[-1].positions))[j]) for j in self.p.joint_names])
        return qs, 1.0, code

    # ------------------------------------------------------------ 場景
    def get_scene(self, components):
        req = GetPlanningScene.Request()
        req.components = PlanningSceneComponents(components=components)
        return self.call(self.get_scene_cli, req).scene

    def scene_object_ids(self):
        sc = self.get_scene(PlanningSceneComponents.WORLD_OBJECT_NAMES
                            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        world = [o.id for o in sc.world.collision_objects]
        attached = {a.object.id: a.link_name for a in sc.robot_state.attached_collision_objects}
        return world, attached

    def acm(self):
        return self.get_scene(PlanningSceneComponents.ALLOWED_COLLISION_MATRIX).allowed_collision_matrix

    def apply_scene(self, ps):
        res = self.call(self.apply_scene_cli, ApplyPlanningScene.Request(scene=ps))
        if not res.success:
            raise RuntimeError("apply_planning_scene 回傳失敗")

    # ------------------------------------------------------------ 執行
    def execute(self, robot_trajectory, timeout=120.0):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = robot_trajectory
        self.exec_count += 1
        gfut = self.exec_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, gfut, timeout_sec=10.0)
        handle = gfut.result()
        if handle is None or not handle.accepted:
            return MoveItErrorCodes.FAILURE
        rfut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=timeout)
        if not rfut.done():
            return MoveItErrorCodes.TIMED_OUT
        return rfut.result().result.error_code.val
