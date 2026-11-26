"""多焊盤探測序列（第三階段）：KiCad 焊盤 → 座標轉換 → 逐點「安全高度 → 沿法線低速接近 → 接觸 → 量測 → 抬升」。

流程（每個焊盤共用 ProbeTask 的規劃 / 驗證 / 拒絕邏輯）：
  1. 讀取焊盤：場景設定的 pcb.kicad（KiCad 板檔 + 篩選）→ Scene.test_points（pcb 座標）
  2. 座標轉換：T_base_pcb（手動或標定檔）→ base；T_flange_tip（工具設定）→ TCP 目標
  3. 姿態：探針軸 = −板面法線；繞軸 yaw 為冗餘自由度（逐一嘗試）
  4. 轉移到焊盤上方安全高度（Pilz PTP，失敗改 OMPL；全程碰撞檢查）
  5. 沿法線直線低速接近（針尖線速度上限；接觸模式停在板面下 overtravel = 彈簧針壓縮量）
  6. 接觸監測（虛擬：針尖 FK）→ 量測介面（本階段 Mock，結果標 simulated）
  7. 沿原路徑回撤到安全高度 → 下一個焊盤；全部完成後回起始姿態

執行模式（safety.authorize）：dry_run（預設，只規劃不送軌跡）/ sim（確認硬體全為 mock 才送軌跡）/ hardware（拒絕）。
"""

import json
import time

import numpy as np
from std_msgs.msg import String

from . import geometry as g
from .measurement import MeasurementRequest
from .moveit_io import error_name
from .ordering import assign_arms, order_points
from .safety import SimulatedContactMonitor, authorize
from .task import CODES, Outcome, _r, trajectory_duration


class SequenceRunner:
    def __init__(self, io, task, seq_cfg, measurement, mode=None, log=print, points=None):
        self.io = io
        self.task = task
        self.cfg = seq_cfg
        self.meas = measurement
        self.mode = mode or seq_cfg["execution"]["mode"]
        self.log = log
        self.points_override = points
        ct = task.tool.compliant_tip
        contact_mode = task.cfg["approach"].get("mode") == "contact"
        self.monitor = SimulatedContactMonitor(
            threshold_m=0.0 if contact_mode else float(task.cfg["approach"]["standoff_gap"]) + 1e-4,
            max_compression_m=ct.travel if (ct is not None and contact_mode) else None)
        self.pub = io.create_publisher(String, "/pcb_probe/measurements", 10)
        self.entries = []

    # ------------------------------------------------------------ 準備
    def selected_points(self):
        sc = self.task.scene
        names = list(self.points_override or self.cfg.get("points") or sc.test_points.keys())
        unknown = [n for n in names if n not in sc.test_points]
        if unknown:
            raise KeyError(f"場景 {sc.name} 沒有測點 {unknown}")
        mx = int(self.cfg["execution"].get("max_points", 0) or 0)
        return names[:mx] if mx > 0 else names

    def plan_order(self, names):
        sc = self.task.scene
        xy = [sc.test_points[n].xyz[:2] for n in names]
        order, length, length0 = order_points(names, xy, self.cfg.get("order", "nearest_2opt"))
        arms = assign_arms(order, [sc.test_points[n].xyz[:2] for n in order], self.cfg.get("arms"))
        return order, {"method": self.cfg.get("order"), "path_length_pcb_m": length,
                       "as_listed_length_pcb_m": length0, "arms": {k: len(v) for k, v in arms.items()}}

    def _markers(self, point=None, targets=None, status=None):
        self.task.marker_sequence = {"order": self.order, "states": {e["point"]: e["state"] for e in self.entries}}
        self.task.publish_markers(point, targets, status)

    # ------------------------------------------------------------ 接觸 + 量測
    def _at_contact(self, q, plan, tp):
        """ProbeTask.execute 在針尖到達停止點時呼叫：settle → 接觸監測 → 量測。"""
        dwell = float(self.cfg.get("settle_s", self.task.cfg["approach"].get("dwell_s", 0.3)))
        if dwell > 0:
            self.io.spin_for(dwell)
        tip = self.io.fk(q, [self.task.p.ik_link])[self.task.p.ik_link] @ self.task.t_ik_tip
        gap = float(np.dot(tip[:3, 3] - plan.targets["surface"], plan.targets["normal"]))
        contact = self.monitor.check({"tip_gap_m": gap})
        req = MeasurementRequest(point=tp.name, net=tp.meta.get("net", tp.note), kind=self.cfg.get("measurement_kind",
                                 "voltage"), reference=self.cfg.get("reference_net", "GND"),
                                 arm=self.cfg["arms"][0]["id"], contact=contact, meta=dict(tp.meta))
        res = self.meas.measure(req)
        msg = dict(res.as_dict(), contact=contact, mode=self.mode)
        self.pub.publish(String(data=json.dumps(msg, ensure_ascii=False, default=float)))
        val = f"{res.value:.4f}" if isinstance(res.value, float) else str(res.value)
        self.log(f"[meas] {tp.name} net={req.net} → {val} {res.unit} [{res.verdict}] "
                 f"（{'模擬' if res.simulated else '實測'}，接觸 {contact['in_contact']}，壓縮 "
                 f"{contact['compression_m'] * 1e3:.2f} mm）")
        return {"contact": contact, "measurement": res.as_dict()}

    # ------------------------------------------------------------ 主流程
    def run(self):
        t0 = time.monotonic()
        n_exec0 = self.io.exec_count   # 本次序列送出的軌跡數 = 差值（同一節點可能跑過其他任務）
        sc = self.task.scene
        report = {"mode": self.mode, "virtual_only": True, "measurement_backend": self.meas.name,
                  "measurement_simulated": bool(self.meas.simulated)}
        names = self.selected_points()
        self.order, oinfo = self.plan_order(names)
        report["order"] = dict(oinfo, points=self.order)
        comps = None
        if self.mode != "dry_run":
            try:
                comps = self.io.hardware_components()
            except Exception as exc:  # noqa: BLE001
                report["hardware_query_error"] = str(exc)
        decision = authorize(self.mode, comps, self.cfg.get("safety"), self.monitor)
        report["safety"] = decision.as_dict()
        if not decision.allowed:
            self.log(f"[safety] 拒絕：{decision.code} — {decision.message}（未送出任何軌跡）")
            report["result"] = Outcome(decision.code, decision.message).as_dict()
            return report
        self.log(f"[safety] {decision.message}")
        self.meas.open()
        execute = self.mode == "sim"
        self.task.cfg["approach"]["dwell_s"] = 0.0   # 停留由 _at_contact 的 settle 處理（量測在 settle 之後）
        q_home = self.io.current_joints()
        chain_start = list(q_home)
        aborted = None
        self._markers(None, None, f"SEQ {len(self.order)} pads ({self.mode})")
        for i, name in enumerate(self.order, start=1):
            tp = sc.test_point(name)
            entry = {"index": i, "point": name, "net": tp.meta.get("net", tp.note), "ref": tp.meta.get("ref"),
                     "pad": tp.meta.get("pad"), "side": tp.meta.get("side"),
                     "pcb_xyz_m": _r(tp.xyz), "state": "planning"}
            self.entries.append(entry)
            p_base = sc.t_base_pcb @ np.append(np.asarray(tp.xyz, dtype=float), 1.0)
            entry["base_xyz_m"] = _r(p_base[:3])
            self._markers(name, None, f"PLAN {i}/{len(self.order)} {name}")
            tp0 = time.monotonic()
            out, plan = self.task.plan_target(tp, start=None if execute else chain_start)
            entry["plan_s"] = round(time.monotonic() - tp0, 3)
            entry["plan"] = {"code": out.code, "message": out.message}
            if not out.ok:
                entry["state"] = "refused"
                entry["plan"]["details"] = out.details
                self.log(f"[{i}/{len(self.order)}] {name}：拒絕 {out.code} — {out.message}")
                self._markers(name, None, f"REFUSED {name} {out.code}")
                if self.cfg["execution"]["on_refuse"] == "abort":
                    aborted = out
                    break
                continue
            m = out.details
            entry["plan"]["metrics"] = {k: m.get(k) for k in (
                "yaw_deg", "transfer_planner", "transfer_duration_s", "approach_duration_s", "waypoints",
                "max_line_deviation_m", "max_orientation_deviation_rad", "end_error_m", "cartesian_mode",
                "approach_timing", "approach_mode", "stop_offset_m", "hover_height_m")}
            entry["tool_axis_in_base"] = _r(plan.targets["stop"][:3, 2])
            if not execute:
                entry["state"] = "planned"
                chain_start = plan.q_hover    # dry-run：下一點從本點的預接近姿態開始（模擬實際序列）
                self.log(f"[{i}/{len(self.order)}] {name}：規劃通過（dry-run，不執行）yaw={m['yaw_deg']:.0f}°")
                self._markers(name, plan.targets, f"PLAN_OK {name}")
                continue
            self.task.on_stop = lambda q, plan=plan, tp=tp: self._at_contact(q, plan, tp)
            ex = self.task.execute(plan)
            self.task.on_stop = None
            entry["execute"] = ex.as_dict()
            if not ex.ok:
                entry["state"] = "error"
                aborted = ex
                self.log(f"[{i}/{len(self.order)}] {name}：執行失敗，中止序列 — {ex.message}")
                self._markers(name, plan.targets, f"FAIL {name}")
                break
            at = ex.details.get("at_stop", {})
            st = at.get("on_stop") or {}
            res = st.get("measurement") or {}
            entry["contact"] = st.get("contact")
            entry["measurement"] = res
            entry["at_stop"] = {k: v for k, v in at.items() if k != "on_stop"}
            if not (st.get("contact") or {}).get("in_contact"):
                entry["state"] = "error"
                aborted = Outcome("CONTACT_NOT_DETECTED", f"{name}：到達接觸點但未確認接觸（{st.get('contact')}）")
                self.log(f"[{i}/{len(self.order)}] {aborted.message}；已回撤，中止序列")
                break
            entry["state"] = res.get("verdict") if res.get("verdict") in ("pass", "fail") else \
                ("error" if res.get("status") == "error" else "measured")
            self._markers(name, plan.targets, f"OK {name} {entry['state']}")
        # ---- 回起始姿態
        home = {"requested": bool(self.cfg["execution"].get("return_home", True))}
        # 執行失敗時手臂狀態不確定，不自動移動；其他情況（含拒絕後中止）回起始姿態
        if home["requested"] and not (aborted is not None and aborted.code == "EXECUTION_FAILED"):
            q_now = self.io.current_joints() if execute else chain_start
            if max(abs(a - b) for a, b in zip(q_now, q_home)) > 1e-4:
                traj, used, tried = self.task.plan_transfer(q_now, q_home, "return_home")
                home.update(planner=used, tried=tried)
                if traj is None:
                    home["result"] = "PLAN_FAILED"
                elif execute:
                    code = self.io.execute(traj)
                    home["result"] = error_name(code)
                    home["duration_s"] = _r(trajectory_duration(traj), 3)
                else:
                    home["result"] = "PLANNED"
            else:
                home["result"] = "ALREADY_HOME"
        report["return_home"] = home
        self.meas.close()
        # ---- 統計
        states = [e["state"] for e in self.entries]
        summary = {s: states.count(s) for s in ("planned", "pass", "fail", "measured", "refused", "error")}
        summary.update(total=len(self.order), attempted=len(self.entries),
                       trajectories_sent=self.io.exec_count - n_exec0, duration_s=round(time.monotonic() - t0, 2))
        report["summary"] = summary
        report["entries"] = self.entries
        if aborted is not None:
            report["result"] = aborted.as_dict()
        elif home.get("result") in ("PLAN_FAILED",) or (execute and home.get("result") not in (None, "SUCCESS",
                                                                                             "ALREADY_HOME")):
            report["result"] = Outcome("EXECUTION_FAILED", f"回起始姿態失敗：{home.get('result')}", home).as_dict()
        else:
            report["result"] = Outcome("OK", f"{len(self.entries)}/{len(self.order)} 個焊盤處理完成："
                                             f"{summary}", summary).as_dict()
        self._markers(None, None, f"DONE {self.mode} pass={summary['pass']} refused={summary['refused']}")
        return report


def frame_chain_report(task):
    """座標轉換鏈摘要：base_T_pcb（來源）、flange_T_tcp、ik_link_T_tcp（launch TCP 檢查）。"""
    from .calibration import FrameChain
    fc = FrameChain(task.scene.t_base_pcb, task.tool.t_flange_tip)
    d = fc.describe()
    d["pcb_pose_source"] = {k: v for k, v in task.scene.pose_source.items() if k != "quality"}
    if task.t_ik_tip is not None:
        e = g.tf_error(task.t_ik_tip, np.eye(4))
        d["ik_link_to_tcp_residual"] = {"pos_m": e[0], "rot_rad": e[1]}
    return d


__all__ = ["SequenceRunner", "frame_chain_report", "CODES"]
