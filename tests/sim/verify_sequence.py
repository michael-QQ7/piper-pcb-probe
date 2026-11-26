#!/usr/bin/env python3
"""第三階段驗收：KiCad 多焊盤探測序列（虛擬 mock，不連真機）。

前提：探針工作站以第三階段工具啟動（TCP 在 120 mm 針尖）：
  PROBE_TOOL=probe_v1_assumed ./scripts/sim.sh --probe --detach --headless
本程式只透過 MoveIt / ros2_control 公開介面操作。

  S1 KiCad 場景 + 標定位姿：TCP = 工具針尖、探針本體與彈簧針頭附著、ACM 只放行針頭↔PCB；焊盤 base 座標 = T_base_pcb·p
  S2 碰撞模型分段有效：針尖壓入 0.5 mm（接觸姿態）有效；壓入 4 mm（針管碰板）必須判碰撞（wc_probe_tool↔wc_pcb）
  S3 安全聯鎖：ros2_control 只有 mock 外掛 → sim 放行；注入非模擬外掛 → 拒絕；hardware 模式 → 拒絕且未送軌跡
  S4 dry-run 全部焊盤：未送軌跡、手臂未動；C1（THT 在元件本體下）被拒絕且接觸含 wc_c1；其餘全部規劃通過
  S5 sim 執行子集：轉移 → 低速直線接近 → 接觸（壓縮 = overtravel）→ 模擬量測 → 回撤 → 回起點；
     量測 simulated=True、針尖線速度 ≤ 上限、回撤 = 接近反向、拒絕的焊盤被跳過
  S6 反面（翻面）場景 dry-run：反面焊盤全部可規劃，工具軸朝 base −z，正面被擋的 C1 THT 焊盤從反面可達
  S7 on_refuse=abort：第一個焊盤被拒絕 → 序列停止、未送任何軌跡
  S8 量測故障注入：SIG_A 開路 → verdict=fail 被記錄，序列繼續
結束時恢復 pcb_kicad_demo 場景。任一項失敗 exit code 1。
"""

import argparse
import copy
import json
import math
import os
import sys
import time

import numpy as np
import rclpy

from pcb_probe import geometry as g
from pcb_probe import scene as sc
from pcb_probe.config import (load_measurement_cfg, load_robot, load_scene, load_sequence, load_task, load_tool,
                              stop_offset)
from pcb_probe.measurement import make_measurement
from pcb_probe.moveit_io import MoveItIO, duration_s
from pcb_probe.safety import authorize
from pcb_probe.sequence import SequenceRunner
from pcb_probe.task import ProbeTask, trajectory_joints


class Verifier:
    def __init__(self, args):
        self.args = args
        self.profile = load_robot(args.robot)
        self.seq = load_sequence(args.sequence)
        self.tool = load_tool(self.seq["tool"])
        self.task_cfg = load_task(self.seq["task"])
        self.io = MoveItIO(self.profile, "pcb_probe_seq_verifier")
        self.results = []

    def record(self, name, passed, **detail):
        self.results.append({"name": name, "passed": bool(passed), "detail": detail})
        print(f"[{'PASS' if passed else 'FAIL'}] {name}  {json.dumps(detail, ensure_ascii=False, default=float)[:1500]}",
              flush=True)

    def make_task(self, scene_name, variant="nominal", task_cfg=None):
        scene = load_scene(scene_name, variant)
        return ProbeTask(self.io, self.profile, self.tool, scene, copy.deepcopy(task_cfg or self.task_cfg),
                         log=lambda m: print("    " + m, flush=True))

    def runner(self, task, mode, seq=None, points=None, mcfg=None):
        m = mcfg or {k: v for k, v in load_measurement_cfg(self.seq["measurement"]).items() if not k.startswith("_")}
        return SequenceRunner(self.io, task, copy.deepcopy(seq or self.seq), make_measurement(m), mode=mode,
                              log=lambda s: print("    " + s, flush=True), points=points)

    # ------------------------------------------------------------------
    def s1_scene(self, task):
        out = task.prepare(apply_scene=True, ready_timeout=self.args.wait)
        world, attached = self.io.scene_object_ids()
        acm = self.io.acm()
        tcp = out.details.get("tcp", {})
        tip_pcb = sc.acm_allowed(acm, sc.PROBE_TIP_ID, task.scene.board.id)
        body_pcb = sc.acm_allowed(acm, sc.PROBE_OBJECT_ID, task.scene.board.id)
        tip_c1 = sc.acm_allowed(acm, sc.PROBE_TIP_ID, "wc_c1")
        tp = task.scene.test_points["TP1.1"]
        p_base = (task.scene.t_base_pcb @ np.append(tp.xyz, 1.0))[:3]
        ref = load_scene("pcb_demo")
        same_pcb = all(np.allclose(task.scene.test_points[f"{n}.1"].xyz, ref.test_points[n].xyz, atol=1e-9)
                       for n in ("TP1", "TP2", "TP3", "TP4"))
        ok = (out.ok and attached.get(sc.PROBE_OBJECT_ID) == self.profile.flange_link
              and attached.get(sc.PROBE_TIP_ID) == self.profile.flange_link and tip_pcb and not body_pcb
              and not tip_c1 and same_pcb and task.scene.pose_source.get("type") == "calibration"
              and abs(tcp.get("flange_to_ik_link_xyz_m", [0, 0, 0])[2] - self.tool.tip_distance) < 1e-9)
        self.record("S1 KiCad 場景 + 標定位姿 + 分段探針", ok, prepare=out.code, message=out.message,
                    test_points=len(task.scene.test_points), pose_source=task.scene.pose_source.get("type"),
                    synthetic_calibration=task.scene.pose_source.get("synthetic"),
                    tcp_flange_to_ik_link_m=tcp.get("flange_to_ik_link_xyz_m"), attached=attached,
                    acm_tip_pcb=tip_pcb, acm_body_pcb=body_pcb, acm_tip_c1=tip_c1,
                    tp1_base_m=[round(float(v), 6) for v in p_base], kicad_tp_equal_phase2=same_pcb,
                    cartesian_mode=out.details.get("cartesian_mode"))
        return ok

    def s2_collision(self, task):
        tp = task.scene.test_points["TP1.1"]
        t_tip_ik = g.inv_tf(task.t_ik_tip)
        q0 = self.io.current_joints()
        detail, ok = {}, True
        for label, off, expect_valid in (("contact_0.5mm", -0.0005, True), ("needle_4mm_into_board", -0.004, False)):
            tg = g.probe_targets(task.scene.t_base_pcb, tp.xyz, tp.normal, math.radians(135), off, 0.025)
            q, _ = self.io.ik(tg["stop"] @ t_tip_ik, q0, False, 0.2)
            if q is None:
                detail[label] = "IK 無解"
                ok = False
                continue
            valid, contacts = self.io.state_validity(q)
            detail[label] = {"valid": valid, "contacts": contacts}
            ok &= valid == expect_valid
            if not expect_valid:
                ok &= any(set(c) == {sc.PROBE_OBJECT_ID, task.scene.board.id} for c in contacts)
        self.record("S2 碰撞模型分段：接觸姿態有效、針管壓入板內判碰撞", ok, **detail)
        return ok

    def s3_safety(self, task):
        comps = self.io.hardware_components()
        allow = authorize("sim", comps, self.seq["safety"])
        fake_real = [dict(c, plugin="agx_arm_ctrl/AgxArmHardware") for c in comps]
        deny = authorize("sim", fake_real, self.seq["safety"])
        n0 = self.io.exec_count
        q0 = self.io.current_joints()
        rep = self.runner(task, "hardware").run()
        q1 = self.io.current_joints()
        ok = (allow.allowed and not deny.allowed and deny.code == "HARDWARE_NOT_ALLOWED"
              and rep["result"]["code"] == "HARDWARE_NOT_ALLOWED" and self.io.exec_count == n0
              and max(abs(a - b) for a, b in zip(q0, q1)) < 1e-9)
        self.record("S3 安全聯鎖（mock 才放行；非模擬 / hardware 模式拒絕）", ok,
                    components=comps, sim_allowed=allow.code, injected_real=deny.code,
                    hardware_mode=rep["result"]["code"], hardware_message=rep["result"]["message"],
                    trajectories_sent=self.io.exec_count - n0)
        return ok

    def s4_dry_run(self, task):
        n0 = self.io.exec_count
        q0 = self.io.current_joints()
        rep = self.runner(task, "dry_run").run()
        q1 = self.io.current_joints()
        ent = {e["point"]: e for e in rep["entries"]}
        refused = sorted(n for n, e in ent.items() if e["state"] == "refused")
        planned = [n for n, e in ent.items() if e["state"] == "planned"]
        c1_contacts = [ent[n]["plan"].get("message", "") for n in refused]
        devs = [e["plan"]["metrics"]["max_line_deviation_m"] for e in rep["entries"] if e["state"] == "planned"]
        ok = (self.io.exec_count == n0 and max(abs(a - b) for a, b in zip(q0, q1)) < 1e-9
              and refused == ["C1.1", "C1.2"] and all("wc_c1" in m for m in c1_contacts)
              and len(planned) == len(ent) - 2 and rep["return_home"].get("result") == "PLANNED"
              and max(devs) < 5e-4)
        self.record("S4 dry-run 全部焊盤（不送軌跡、元件下焊盤被拒絕）", ok, summary=rep["summary"],
                    refused=refused, refused_reason=c1_contacts[:1], order=rep["order"]["points"],
                    order_length_m=round(rep["order"]["path_length_pcb_m"], 4),
                    as_listed_length_m=round(rep["order"]["as_listed_length_pcb_m"], 4),
                    max_line_deviation_m=max(devs), trajectories_sent=self.io.exec_count - n0)
        return ok

    def s5_sim(self, task):
        pts = ["TP1.1", "C1.1", "TP2.1", "R2.1", "U1.1"]
        n0 = self.io.exec_count
        q0 = self.io.current_joints()
        approach_checks = {}

        orig_execute = task.execute

        def spy_execute(plan):   # 記錄接近 / 回撤軌跡以檢查速度與「回撤 = 接近反向」
            seg = dict(plan.segments)
            qa = trajectory_joints(seg["approach"], self.profile.joint_names)
            qr = trajectory_joints(seg["retract"], self.profile.joint_names)
            ta = [duration_s(p.time_from_start) for p in seg["approach"].joint_trajectory.points]
            tips = [task._tip_of(q)[:3, 3] for q in qa]
            v = max(np.linalg.norm(b - a) / max(t1 - t0, 1e-9) for a, b, t0, t1 in zip(tips, tips[1:], ta, ta[1:]))
            approach_checks[plan.point] = {
                "peak_tcp_speed_mps": v,
                "retract_is_reverse": len(qa) == len(qr) and max(
                    max(abs(x - y) for x, y in zip(a, b)) for a, b in zip(qa, reversed(qr))) == 0.0}
            return orig_execute(plan)

        task.execute = spy_execute
        try:
            rep = self.runner(task, "sim", points=pts).run()
        finally:
            task.execute = orig_execute
        q1 = self.io.current_joints()
        ent = {e["point"]: e for e in rep["entries"]}
        done = [n for n in pts if ent[n]["state"] == "pass"]
        vmax = float(self.task_cfg["approach"]["max_tcp_speed"])
        ov = -stop_offset(self.task_cfg)
        at = {n: ent[n]["at_stop"] for n in done}
        meas = {n: ent[n]["measurement"] for n in done}
        ok = (sorted(done) == sorted(set(pts) - {"C1.1"}) and ent["C1.1"]["state"] == "refused"
              and all(abs(a["gap_error_m"]) < 5e-5 and a["lateral_error_m"] < 5e-5 for a in at.values())
              and all(abs(ent[n]["contact"]["compression_m"] - ov) < 5e-5 for n in done)
              and all(m["simulated"] and m["instrument"] == "mock" for m in meas.values())
              and all(c["peak_tcp_speed_mps"] <= vmax * 1.05 and c["retract_is_reverse"]
                      for c in approach_checks.values())
              and rep["return_home"].get("result") == "SUCCESS"
              and max(abs(a - b) for a, b in zip(q0, q1)) < 1e-3
              and self.io.exec_count - n0 == 3 * len(done) + 1)
        self.record("S5 sim 執行：接近 → 接觸 → 模擬量測 → 回撤 → 回起點", ok, summary=rep["summary"],
                    done=done, refused=["C1.1"] if ent["C1.1"]["state"] == "refused" else [],
                    at_stop={n: {k: round(v, 7) for k, v in a.items()} for n, a in at.items()},
                    measurements={n: {"value": round(m["value"], 4), "unit": m["unit"], "verdict": m["verdict"],
                                      "simulated": m["simulated"]} for n, m in meas.items()},
                    approach=approach_checks, return_home=rep["return_home"].get("result"),
                    trajectories_sent=self.io.exec_count - n0, final_joint_change_rad=max(
                        abs(a - b) for a, b in zip(q0, q1)))
        return ok

    def s6_bottom(self):
        task = self.make_task("pcb_kicad_bottom")
        out = task.prepare(apply_scene=True, ready_timeout=self.args.wait)
        if not out.ok:
            self.record("S6 反面（翻面）場景 dry-run", False, prepare=out.as_dict())
            return False
        seq = load_sequence("kicad_bottom")
        rep = self.runner(task, "dry_run", seq=seq).run()
        axes = [e.get("tool_axis_in_base") for e in rep["entries"] if e["state"] == "planned"]
        ok = (rep["summary"]["planned"] == rep["summary"]["total"] and rep["summary"]["total"] >= 10
              and all(np.allclose(a, [0, 0, -1], atol=1e-6) for a in axes)
              and {"C1.1", "C1.2", "TP5.1"} <= {e["point"] for e in rep["entries"] if e["state"] == "planned"}
              and all(e["side"] == "bottom" for e in rep["entries"]))
        tp5 = next(e for e in rep["entries"] if e["point"] == "TP5.1")
        self.record("S6 反面（翻面）場景 dry-run", ok, summary=rep["summary"], tp5_base_m=tp5["base_xyz_m"],
                    tool_axis=tp5.get("tool_axis_in_base"))
        return ok

    def s7_abort(self, task):
        seq = copy.deepcopy(self.seq)
        seq["execution"]["on_refuse"] = "abort"
        seq["order"] = "as_listed"
        n0 = self.io.exec_count
        rep = self.runner(task, "sim", seq=seq, points=["C1.1", "TP1.1"]).run()
        ok = (rep["result"]["code"] == "APPROACH_BLOCKED" and len(rep["entries"]) == 1
              and self.io.exec_count == n0 and rep["return_home"].get("result") == "ALREADY_HOME")
        self.record("S7 on_refuse=abort：第一點被拒絕即停止", ok, result=rep["result"]["code"],
                    attempted=[e["point"] for e in rep["entries"]], trajectories_sent=self.io.exec_count - n0)
        return ok

    def s8_fault(self, task):
        m = {k: v for k, v in load_measurement_cfg(self.seq["measurement"]).items() if not k.startswith("_")}
        m["faults"] = {"SIG_A": "open"}
        rep = self.runner(task, "sim", points=["TP3.1", "TP4.1"], mcfg=m).run()
        ent = {e["point"]: e for e in rep["entries"]}
        ok = (ent["TP3.1"]["state"] == "fail" and ent["TP4.1"]["state"] == "pass"
              and ent["TP3.1"]["measurement"]["simulated"] and rep["result"]["code"] == "OK")
        self.record("S8 量測故障注入（SIG_A 開路 → fail，序列繼續）", ok,
                    tp3=ent["TP3.1"]["measurement"], tp4_verdict=ent["TP4.1"]["state"])
        return ok

    def run(self):
        t0 = time.monotonic()
        try:
            task = self.make_task(self.seq["scene"])
            if self.s1_scene(task):
                self.s2_collision(task)
                self.s3_safety(task)
                self.s4_dry_run(task)
                self.s5_sim(task)
                self.s7_abort(task)
                self.s8_fault(task)
                self.s6_bottom()
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            self.record("執行例外", False, error=repr(exc))
        finally:
            try:   # 恢復第三階段正面場景
                self.make_task(self.seq["scene"]).apply_scene()
            except Exception:  # noqa: BLE001
                pass
        passed = all(r["passed"] for r in self.results)
        report = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "virtual_only": True, "robot": self.args.robot,
                  "sequence": self.args.sequence, "tool": self.tool.name, "duration_s": round(time.monotonic() - t0, 1),
                  "passed": passed, "results": self.results}
        n = sum(r["passed"] for r in self.results)
        print(f"\n==== 結果：{n}/{len(self.results)} 通過，耗時 {report['duration_s']}s ====", flush=True)
        return report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default=os.environ.get("PROBE_ROBOT", "piper_x"))
    ap.add_argument("--sequence", default="kicad_demo")
    ap.add_argument("--report", default="")
    ap.add_argument("--wait", type=float, default=60.0)
    args = ap.parse_args()
    rclpy.init()
    v = Verifier(args)
    try:
        report = v.run()
    finally:
        v.io.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if args.report:
        os.makedirs(os.path.dirname(os.path.abspath(args.report)), exist_ok=True)
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2, default=float)
        print(f"報告：{args.report}")
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
