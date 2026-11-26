#!/usr/bin/env python3
"""PCB 單測點探針任務驗收（虛擬 mock，不連真機）。

前提：已啟動探針工作站 `./scripts/sim.sh --probe`（TCP 在針尖）。本程式只透過 MoveIt / ros2_control 公開介面操作。

  P1 場景與 TCP：碰撞物件齊全、探針附著於法蘭、底座↔工作台允許接觸、TCP = 針尖、獨立 URDF FK 一致
  P2 碰撞檢查有效：針尖插入板內的狀態必須被判為碰撞（探針 ↔ PCB），帶碰撞檢查的 IK 必須無解
  P3 正常測點 TP1：上方 → 直線接近 → 停在間隙 → 原路回撤 → 回起點；量測間隙、直線度、TF、回撤 = 接近反向
  P4 其他測點 TP2–TP4：規劃與驗證全部通過（只規劃不執行）
  P5 障礙物擋住接近路徑：拒絕執行（APPROACH_BLOCKED，接觸含障礙物），未送出軌跡、手臂未移動
  P6 不可達測點：拒絕執行（TARGET_UNREACHABLE），未送出軌跡、手臂未移動
  P7 板外測點：設定檢查拒絕（CONFIG_INVALID）
結束時恢復 nominal 場景。任一項失敗 exit code 1。
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from pcb_probe import geometry as g
from pcb_probe.config import TestPoint, load_robot, load_scene, load_task, load_tool
from pcb_probe.moveit_io import MoveItIO
from pcb_probe.task import ProbeTask, trajectory_joints


class Verifier:
    def __init__(self, args):
        self.args = args
        self.profile = load_robot(args.robot)
        self.tool = load_tool(args.tool or self.profile.default_tool)
        self.task_cfg = load_task(args.task)
        self.io = MoveItIO(self.profile, "pcb_probe_verifier")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.io)
        self.results = []

    def record(self, name, passed, **detail):
        self.results.append({"name": name, "passed": bool(passed), "detail": detail})
        flag = "PASS" if passed else "FAIL"
        print(f"[{flag}] {name}  {json.dumps(detail, ensure_ascii=False, default=float)}", flush=True)

    def make_task(self, variant):
        scene = load_scene(self.args.scene, variant)
        return ProbeTask(self.io, self.profile, self.tool, scene, self.task_cfg,
                         log=lambda m: print("    " + m, flush=True))

    def tf_tip(self):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.io, timeout_sec=0.05)
            try:
                t = self.tf_buffer.lookup_transform(self.profile.base_frame, self.profile.ik_link, Time())
                tr, q = t.transform.translation, t.transform.rotation
                return g.make_tf(g.quat_to_matrix([q.x, q.y, q.z, q.w]), [tr.x, tr.y, tr.z])
            except Exception:  # noqa: BLE001
                continue
        raise RuntimeError("TF 不可用")

    # ------------------------------------------------------------------
    def p1_prepare(self, task):
        out = task.prepare(apply_scene=True, ready_timeout=self.args.wait)
        world, attached = self.io.scene_object_ids()
        acm = self.io.acm()
        from pcb_probe.scene import PROBE_OBJECT_ID, acm_allowed
        mount_ok = all(acm_allowed(acm, task.scene.table_id, l) for l in self.profile.mount_touch_links)
        tcp = out.details.get("tcp", {})
        ok = out.ok and mount_ok and attached.get(PROBE_OBJECT_ID) == self.profile.flange_link
        self.record("P1 場景與 TCP", ok, prepare=out.code, message=out.message,
                    world_objects=sorted(world), attached=attached, mount_allowed=mount_ok,
                    tcp_residual_m=tcp.get("residual_ik_to_tip_pos_m"),
                    flange_to_tcp_xyz_m=tcp.get("flange_to_ik_link_xyz_m"),
                    urdf_fk_vs_moveit=out.details.get("urdf_fk_vs_moveit"))
        return ok

    def p2_collision_active(self, task):
        tp = task.scene.test_point("TP1")
        tg = g.probe_targets(task.scene.t_base_pcb, tp.xyz, tp.normal, math.radians(45), -0.003, 0.045)
        t_tip_ik = g.inv_tf(task.t_ik_tip)
        q0 = self.io.current_joints()
        q_in, _ = self.io.ik(tg["stop"] @ t_tip_ik, q0, False, 0.2)  # 針尖在板面下 3 mm
        q_hover, _ = self.io.ik(tg["hover"] @ t_tip_ik, q0, True, 0.2)
        q_in_cc, _ = self.io.ik(tg["stop"] @ t_tip_ik, q0, True, 0.2)
        detail = {"ik_inside_board": q_in is not None, "ik_hover_with_cc": q_hover is not None,
                  "ik_inside_with_cc_rejected": q_in_cc is None}
        ok = q_in is not None and q_hover is not None and q_in_cc is None
        if q_in is not None:
            valid, contacts = self.io.state_validity(q_in)
            detail.update(inside_valid=valid, inside_contacts=contacts)
            ok &= (not valid) and any(set(c) == {"wc_probe_tool", "wc_pcb"} for c in contacts)
        if q_hover is not None:
            valid, contacts = self.io.state_validity(q_hover)
            detail.update(hover_valid=valid)
            ok &= valid
        self.record("P2 碰撞檢查有效（針尖插入板內必須判碰撞）", ok, **detail)
        return ok

    def p3_nominal(self, task, point="TP1"):
        q_before = self.io.current_joints()
        n_exec0 = self.io.exec_count
        out, plan = task.plan_point(point)
        if not out.ok:
            self.record(f"P3 正常測點 {point} 接近與回撤", False, plan=out.as_dict())
            return False
        approach = dict(plan.segments)["approach"]
        retract = dict(plan.segments)["retract"]
        qa = trajectory_joints(approach, self.profile.joint_names)
        qr = trajectory_joints(retract, self.profile.joint_names)
        same_path = len(qa) == len(qr) and max(
            max(abs(x - y) for x, y in zip(a, b)) for a, b in zip(qa, reversed(qr))) == 0.0
        tf_check = {}

        def on_stop(q):
            tip_tf = self.tf_tip() @ task.t_ik_tip
            d = tip_tf[:3, 3] - plan.targets["surface"]
            gap = float(np.dot(d, plan.targets["normal"]))
            tf_check.update(tf_gap_m=gap, tf_target_err_m=float(np.linalg.norm(tip_tf[:3, 3] - plan.targets["stop"][:3, 3])))
            return dict(tf_check)

        task.on_stop = on_stop
        ex = task.execute(plan)
        task.on_stop = None
        at = ex.details.get("at_stop", {})
        q_after = self.io.current_joints()
        gap_cfg = float(self.task_cfg["approach"]["standoff_gap"])
        tol = self.args.gap_tol
        ok = (ex.ok and same_path
              and abs(at.get("gap_error_m", 1)) < tol and at.get("lateral_error_m", 1) < tol
              and abs(tf_check.get("tf_gap_m", 1) - gap_cfg) < tol
              and out.details["max_line_deviation_m"] < float(self.task_cfg["validation"]["max_line_deviation"])
              and max(abs(a - b) for a, b in zip(q_before, q_after)) < 1e-3
              and self.io.exec_count - n_exec0 == len(plan.segments))
        self.record(f"P3 正常測點 {point} 接近與回撤", ok,
                    yaw_deg=plan.yaw_deg, planner=out.details.get("transfer_planner"),
                    standoff_gap_m=gap_cfg, measured_gap_m=at.get("tip_gap_m"),
                    lateral_error_m=at.get("lateral_error_m"), axis_error_rad=at.get("axis_error_rad"),
                    tf_gap_m=tf_check.get("tf_gap_m"), tf_target_err_m=tf_check.get("tf_target_err_m"),
                    max_line_deviation_m=out.details["max_line_deviation_m"],
                    approach_points=len(qa), retract_is_reversed_approach=same_path,
                    segments=ex.details.get("segments"), trajectories_sent=self.io.exec_count - n_exec0,
                    final_joint_error_rad=max(abs(a - b) for a, b in zip(q_before, q_after)))
        return ok

    def p4_other_points(self, task):
        res = {}
        ok = True
        for name in task.scene.test_points:
            if name == "TP1":
                continue
            out, plan = task.plan_point(name)
            res[name] = {"code": out.code, "yaw_deg": plan.yaw_deg if plan else None,
                         "line_dev_m": out.details.get("max_line_deviation_m")}
            ok &= out.ok
        self.record("P4 其他測點規劃與驗證（不執行）", ok, points=res)
        return ok

    def _refusal(self, label, task, point, expect_code, expect_contact=None):
        prep = task.prepare(apply_scene=True, ready_timeout=self.args.wait)
        q_before = self.io.current_joints()
        n0 = self.io.exec_count
        out, plan = task.plan_point(point) if prep.ok else (prep, None)
        q_after = self.io.current_joints()
        moved = max(abs(a - b) for a, b in zip(q_before, q_after))
        contacts = []
        for c in out.details.get("candidates", []):
            contacts += c.get("contacts", [])
        ok = (out.code == expect_code and plan is None and self.io.exec_count == n0 and moved < 1e-6)
        if expect_contact:
            ok &= any(expect_contact in c for c in contacts)
        self.record(label, ok, variant=task.scene.variant, code=out.code, message=out.message,
                    trajectories_sent=self.io.exec_count - n0, joint_change_rad=moved,
                    contacts=sorted({tuple(c) for c in contacts}),
                    candidate_codes=sorted({c["code"] for c in out.details.get("candidates", [])}))
        return ok

    def p7_off_board(self, task):
        task.scene.test_points["TP_OFF"] = TestPoint("TP_OFF", [0.130, 0.040, 0.0], [0, 0, 1], "板外")
        out, plan = task.plan_point("TP_OFF")
        ok = out.code == "CONFIG_INVALID" and plan is None
        self.record("P7 板外測點被設定檢查拒絕", ok, code=out.code, message=out.message)
        return ok

    def run(self):
        t0 = time.monotonic()
        try:
            nominal = self.make_task("nominal")
            if self.p1_prepare(nominal):
                self.p2_collision_active(nominal)
                self.p3_nominal(nominal, "TP1")
                self.p4_other_points(nominal)
                self._refusal("P5 障礙物擋住接近路徑 → 拒絕執行", self.make_task("blocked"), "TP1",
                              "APPROACH_BLOCKED", expect_contact="wc_obstacle_bridge")
                self._refusal("P6 不可達測點 → 拒絕執行並回報原因", self.make_task("far_board"), "TP1",
                              "TARGET_UNREACHABLE")
                self.p7_off_board(self.make_task("nominal"))
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            self.record("執行例外", False, error=repr(exc))
        finally:
            try:
                self.make_task("nominal").apply_scene()   # 恢復正常場景
            except Exception as exc:  # noqa: BLE001
                print(f"恢復場景失敗：{exc!r}")
        passed = bool(self.results) and all(r["passed"] for r in self.results)
        total = time.monotonic() - t0
        report = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "virtual_only": True,
                  "robot": self.profile.name, "tool": self.tool.name, "scene": self.args.scene,
                  "duration_s": round(total, 1), "passed": passed, "results": self.results}
        if self.args.report:
            os.makedirs(os.path.dirname(self.args.report) or ".", exist_ok=True)
            with open(self.args.report, "w", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2, default=float)
        n = sum(r["passed"] for r in self.results)
        print(f"\n==== 探針任務驗收（{self.profile.name}）：{n}/{len(self.results)} 通過，耗時 {total:.1f}s ====",
              flush=True)
        return passed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default=os.environ.get("PROBE_ROBOT", "piper_x"))
    ap.add_argument("--tool", default=None, help="預設取機型設定的 default_tool")
    ap.add_argument("--scene", default="pcb_demo")
    ap.add_argument("--task", default="single_point")
    ap.add_argument("--gap-tol", type=float, default=5e-5, help="間隙 / 橫向誤差容差 (m)")
    ap.add_argument("--wait", type=float, default=90.0)
    ap.add_argument("--report", default="")
    args = ap.parse_args()
    rclpy.init()
    v = Verifier(args)
    ok = v.run()
    v.io.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
