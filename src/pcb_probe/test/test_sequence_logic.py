"""第三階段純邏輯：設定整合、排序、量測介面、安全聯鎖、接觸監測、時間參數化、離線可達性（不需要 ROS）。"""

import math
import os

import numpy as np
import pytest

from pcb_probe import geometry as g
from pcb_probe.config import (ConfigError, check_tool_for_task, load_measurement_cfg, load_robot, load_scene,
                              load_sequence, load_task, load_tool, stop_offset, validate_test_point)
from pcb_probe.measurement import MeasurementRequest, MockMeasurement, ScpiDmmMeasurement, judge, make_measurement
from pcb_probe.ordering import assign_arms, order_points
from pcb_probe.safety import (HARDWARE_ENV, ForceContactMonitor, SimulatedContactMonitor, authorize)
from pcb_probe.trajectory import max_tcp_speed, time_parameterize_line, trapezoid_times

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))


# ---------------------------------------------------------------- 設定
def test_kicad_scene_and_calibrated_pose():
    s = load_scene("pcb_kicad_demo")
    assert s.pose_source["type"] == "calibration" and s.pose_source["synthetic"]
    assert "TP1.1" in s.test_points and "U1.5" not in s.test_points and "TP5.1" not in s.test_points
    tp = s.test_points["TP1.1"]
    assert tp.xyz == pytest.approx([0.05, 0.04, 0.0]) and tp.meta["net"] == "+3V3"
    assert validate_test_point(s, tp) is None
    # 標定位姿與第二階段名義位姿相差不到 1 mm（合成：0.4 mm 平移、0.3° 旋轉）
    s0 = load_scene("pcb_kicad_demo", "nominal_pose")
    d = np.linalg.norm((s.t_base_pcb @ [0.05, 0.04, 0, 1])[:3] - (s0.t_base_pcb @ [0.05, 0.04, 0, 1])[:3])
    assert 1e-4 < d < 1e-3


def test_bottom_scene_normals():
    s = load_scene("pcb_kicad_bottom")
    tp = s.test_points["TP5.1"]
    assert tp.xyz[2] == pytest.approx(-0.0016) and tp.normal == [0.0, 0.0, -1.0]
    assert validate_test_point(s, tp) is None
    n_base = s.t_base_pcb[:3, :3] @ tp.normal
    assert n_base == pytest.approx([0, 0, 1])           # 翻面後反面法線朝上
    p = (s.t_base_pcb @ np.append(tp.xyz, 1))[:3]
    assert p == pytest.approx([0.25, -0.01, 0.0216])
    tg = g.probe_targets(s.t_base_pcb, tp.xyz, tp.normal, 0.0, -0.0005, 0.025)
    assert tg["stop"][:3, 2] == pytest.approx([0, 0, -1])   # 工具 z 軸朝下
    assert tg["stop"][2, 3] == pytest.approx(0.0216 - 0.0005)


def test_tool_and_task_contact_config():
    tool = load_tool("probe_v1_assumed")
    assert tool.tip_distance == pytest.approx(0.120)
    probe_len = tool.tip_distance - min(s.z_from for s in tool.segments if s.name.startswith("probe"))
    assert probe_len == pytest.approx(0.100)                           # 探針長度 100 mm（假設）
    assert max(s.radius for s in tool.segments if s.name == "probe_body") * 2 == pytest.approx(0.010)
    assert tool.assumptions["flange_to_tip_m"]["status"] == "assumption"
    task = load_task("multi_pad")
    assert stop_offset(task) == pytest.approx(-0.0005)
    assert check_tool_for_task(tool, task) is None
    assert "compliant_tip" in check_tool_for_task(load_tool("probe_demo"), task)
    assert stop_offset(load_task("single_point")) == pytest.approx(0.002)


def test_sequence_and_measurement_configs():
    seq = load_sequence("kicad_demo")
    assert seq["execution"]["mode"] == "dry_run"             # 出廠預設只做 dry-run
    assert seq["safety"]["allow_hardware"] is False
    for name in ("kicad_demo", "kicad_bottom"):
        sq = load_sequence(name)
        load_scene(sq["scene"])
        load_tool(sq["tool"])
        load_task(sq["task"])
        load_measurement_cfg(sq["measurement"])


def test_config_rejections(tmp_path, monkeypatch):
    root = tmp_path / "config"
    for sub in ("scenes", "boards", "task", "sequence"):
        (root / sub).mkdir(parents=True)
    import shutil
    shutil.copy(os.path.join(HERE, "..", "config", "boards", "pcb_demo.kicad_pcb"), root / "boards")
    monkeypatch.setenv("PCB_PROBE_CONFIG_DIR", str(root))
    (root / "scenes" / "bad.yaml").write_text(
        "pcb:\n  pose: {xyz: [0, 0, 0]}\n  board: {size: [0.1, 0.07, 0.0016]}\n"
        "  kicad: {file: boards/pcb_demo.kicad_pcb, select: {refs: ['TP*']}}\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="不一致"):
        load_scene("bad")
    (root / "scenes" / "bad2.yaml").write_text(
        "pcb:\n  pose: {xyz: [0, 0, 0]}\n  board: {}\n"
        "  kicad: {file: boards/pcb_demo.kicad_pcb, origin: page}\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="board_lower_left"):
        load_scene("bad2")
    (root / "scenes" / "bad3.yaml").write_text(
        "pcb:\n  pose: {calibration: calib/none.yaml}\n  board: {size: [0.1, 0.08, 0.0016]}\n"
        "  test_points: {A: {xyz: [0.01, 0.01, 0]}}\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="標定檔"):
        load_scene("bad3")
    (root / "task" / "t.yaml").write_text("approach: {standoff_gap: 0.002, approach_distance: 0.02, "
                                          "cartesian_step: 0.001, mode: contact, contact_overtravel: 0.01}\n",
                                          encoding="utf-8")
    with pytest.raises(ConfigError, match="contact_overtravel"):
        load_task("t")
    (root / "sequence" / "s.yaml").write_text("execution: {mode: real}\n", encoding="utf-8")
    with pytest.raises(ConfigError):
        load_sequence("s")


# ---------------------------------------------------------------- 排序 / 雙臂預留
def test_ordering_shortens_path():
    names = ["A", "B", "C", "D", "E"]
    xy = [(0, 0), (10, 0), (1, 0), (11, 0), (2, 0)]
    order, length, length0 = order_points(names, xy, "nearest_2opt")
    assert order == ["A", "C", "E", "B", "D"] and length == pytest.approx(11.0) and length0 > length
    assert order_points(names, xy, "as_listed")[0] == names
    with pytest.raises(ValueError):
        order_points(names, xy, "random")


def test_assign_arms():
    names, xy = ["L1", "R1", "M"], [(0.01, 0), (0.09, 0), (0.05, 0)]
    one = assign_arms(names, xy, [{"id": "arm0"}])
    assert one == {"arm0": names}
    two = assign_arms(names, xy, [{"id": "left", "zone_x": [0, 0.045]}, {"id": "right", "zone_x": [0.055, 0.1]}])
    assert "L1" in two["left"] and "R1" in two["right"]
    assert (two["left"] + two["right"]).count("M") == 1          # 區域外的點分給最近的手臂（恰好一次）


# ---------------------------------------------------------------- 量測
def test_mock_measurement_is_marked_simulated_and_judges():
    m = make_measurement({k: v for k, v in load_measurement_cfg("mock_demo").items() if not k.startswith("_")})
    assert isinstance(m, MockMeasurement) and m.simulated
    m.open()
    r = m.measure(MeasurementRequest("TP1.1", "+3V3", contact={"in_contact": True}))
    assert r.simulated and r.instrument == "mock" and r.unit == "V" and r.verdict == "pass"
    assert r.value == pytest.approx(3.3, abs=0.02)
    skipped = m.measure(MeasurementRequest("TP1.1", "+3V3", contact={"in_contact": False}))
    assert skipped.status == "skipped" and skipped.value is None
    m.faults = {"SIG_A": "open"}
    bad = m.measure(MeasurementRequest("TP3.1", "SIG_A", contact={"in_contact": True}))
    assert bad.verdict == "fail" and "開路" in bad.message
    short = m.measure(MeasurementRequest("R2.2", "GND", kind="short", reference="GND", contact={"in_contact": True}))
    assert short.verdict == "fail"
    unknown = m.measure(MeasurementRequest("X", "NOPE", contact={"in_contact": True}))
    assert unknown.status == "error"
    # 可重現（固定種子）
    a = MockMeasurement(nets={"N": {"voltage": 1.0}}, seed=5)
    b = MockMeasurement(nets={"N": {"voltage": 1.0}}, seed=5)
    a.open(), b.open()
    req = MeasurementRequest("P", "N", contact={"in_contact": True})
    assert a.measure(req).value == b.measure(req).value
    with pytest.raises(NotImplementedError):
        ScpiDmmMeasurement().open()
    assert judge(1.0, {"voltage": 1.05, "tolerance": 0.1}, "voltage") == "pass"
    assert judge(5.0, {"max_ohm": 2}, "continuity") == "fail"


# ---------------------------------------------------------------- 安全
MOCK = [{"name": "FakeSystem", "type": "system", "plugin": "mock_components/GenericSystem", "state": "active"}]
REAL = [{"name": "PiperX", "type": "system", "plugin": "agx_arm_hardware/AgxArmSystem", "state": "active"}]


def test_safety_interlock(monkeypatch):
    assert authorize("dry_run", None).allowed
    assert authorize("sim", MOCK).allowed
    d = authorize("sim", REAL)
    assert not d.allowed and d.code == "HARDWARE_NOT_ALLOWED"
    assert authorize("sim", MOCK + REAL).code == "HARDWARE_NOT_ALLOWED"
    assert authorize("sim", None).code == "SAFETY_CHECK_FAILED"
    assert authorize("sim", []).code == "SAFETY_CHECK_FAILED"
    assert authorize("teleport", MOCK).code == "CONFIG_INVALID"
    # hardware：即使設定與環境變數都打開，本階段仍拒絕
    monkeypatch.setenv(HARDWARE_ENV, "I_ACCEPT_REAL_CONTACT_RISK")
    d = authorize("hardware", MOCK, {"allow_hardware": True}, ForceContactMonitor())
    assert not d.allowed and d.code == "HARDWARE_NOT_ALLOWED"


def test_contact_monitor():
    m = SimulatedContactMonitor(threshold_m=0.0, max_compression_m=0.0015)
    assert m.check({"tip_gap_m": -0.0005})["in_contact"]
    assert not m.check({"tip_gap_m": 0.0003})["in_contact"]
    over = m.check({"tip_gap_m": -0.002})
    assert not over["in_contact"] and over["over_compression"]
    with pytest.raises(NotImplementedError):
        ForceContactMonitor().check({})


# ---------------------------------------------------------------- 時間參數化
def test_trapezoid_and_line_timing():
    s = np.linspace(0, 0.025, 26)
    t, sd = trapezoid_times(s, 0.01, 0.05)
    assert t[0] == 0 and np.all(np.diff(t) > 0) and sd.max() <= 0.01 + 1e-12
    assert t[-1] == pytest.approx(0.025 / 0.01 + 0.01 / 0.05)            # 梯形總時間 = S/v + v/a
    t, sd = trapezoid_times(np.linspace(0, 0.001, 5), 0.01, 0.05)          # 三角形
    assert sd.max() <= math.sqrt(0.05 * 0.001) + 1e-12
    qs = np.column_stack([np.linspace(0, 0.2, 26), np.zeros(26)])
    tips = np.column_stack([np.zeros(26), np.zeros(26), np.linspace(0.04, 0.015, 26)])
    times, vel, info = time_parameterize_line(qs, tips, 0.01, 0.05)
    assert max_tcp_speed(times, tips) <= 0.01 + 1e-9 and info["limited_by"] == "tcp_speed"
    assert vel[0] == pytest.approx([0, 0]) and vel[-1] == pytest.approx([0, 0])
    times2, vel2, info2 = time_parameterize_line(qs, tips, 0.01, 0.05, joint_vmax=[0.5, 0.5], vel_scale=0.05)
    assert np.abs(vel2).max() <= 0.025 + 1e-9 and info2["limited_by"] == "joint_velocity"
    assert times2[-1] > times[-1]


# ---------------------------------------------------------------- 離線可達性
def test_offline_reachability_with_official_urdf():
    from pcb_probe.reach import ChainKinematics, analyze, find_description_urdf
    profile = load_robot("piper_x")
    try:
        urdf = find_description_urdf(profile, WS)
    except FileNotFoundError:
        pytest.skip("官方原始碼未取得（scripts/setup_sources.sh）")
    with open(urdf, encoding="utf-8") as f:
        xml = f.read()
    chain = g.UrdfChain(xml, profile.base_frame, profile.flange_link)
    kin = ChainKinematics(chain, profile.joint_names)
    q = [0.3, 1.2, -1.1, 0.2, 0.4, -0.5]
    target = kin.fk(q)
    sol, info = kin.ik(target, [[0, 1, -1, 0, 0, 0]])
    assert sol is not None and g.tf_error(kin.fk(sol), target)[0] < 1e-5
    jac, _ = kin.jacobian(q)
    dq = 1e-6
    q2 = list(q)
    q2[1] += dq
    num = (kin.fk(q2)[:3, 3] - target[:3, 3]) / dq
    assert num == pytest.approx(jac[:3, 1], abs=1e-5)                       # 解析 Jacobian = 數值差分
    rows = analyze(load_scene("pcb_kicad_demo"), load_tool("probe_v1_assumed"), profile, load_task("multi_pad"), xml,
                   points=["TP1.1", "TP4.1"])
    assert all(r["reachable"] for r in rows)
    far = load_scene("pcb_demo", "far_board")
    rows = analyze(far, load_tool("probe_v1_assumed"), profile, load_task("multi_pad"), xml, points=["TP1"],
                   yaw_deg=[0.0])
    assert not rows[0]["reachable"]                                          # 板中心距底座 0.8 m：不可達
