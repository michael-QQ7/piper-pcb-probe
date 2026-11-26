"""PCB ↔ 基座標定、TCP 樞軸標定、座標轉換鏈（不需要 ROS）。"""

import math
import os

import numpy as np
import pytest

from pcb_probe import geometry as g
from pcb_probe.calibration import (Calibration, CalibrationError, FrameChain, ManualFiducials, ProbeTouchFiducials,
                                   VisionFiducials, calibrate_fiducials, fit_planar_transform, fit_rigid_transform,
                                   matrix_to_rpy, pivot_calibration)

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(os.path.dirname(HERE), "config")


def _apply(t, pts):
    return [(t @ np.append(p, 1.0))[:3] for p in pts]


def test_rigid_fit_recovers_pose_exactly_and_with_noise():
    truth = g.tf_from_xyz_rpy([0.21, -0.05, 0.03], [0.01, -0.02, 0.7])
    src = [[0.005, 0.005, 0], [0.095, 0.005, 0], [0.005, 0.075, 0], [0.06, 0.05, 0]]
    t, info = fit_rigid_transform(src, _apply(truth, src))
    assert g.tf_error(t, truth)[0] < 1e-12 and g.tf_error(t, truth)[1] < 1e-12
    assert info["max_m"] < 1e-12
    rng = np.random.default_rng(3)
    noisy = [p + rng.normal(0, 2e-5, 3) for p in _apply(truth, src)]
    t2, info2 = fit_rigid_transform(src, noisy)
    assert g.tf_error(t2, truth)[0] < 1e-4 and info2["rms_m"] < 5e-5


def test_rigid_fit_rejects_degenerate():
    with pytest.raises(CalibrationError):
        fit_rigid_transform([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [1, 0, 0]])
    with pytest.raises(CalibrationError):   # 共線
        fit_rigid_transform([[0, 0, 0], [0.05, 0, 0], [0.1, 0, 0]], [[0, 0, 0], [0.05, 0, 0], [0.1, 0, 0]])


def test_rigid_fit_handles_flipped_board():
    """翻面（繞 x 轉 180°）不可被當成鏡射：det(R) 必須 = +1。"""
    truth = g.tf_from_xyz_rpy([0.22, 0.04, 0.02], [math.pi, 0, 0])
    src = [[0.0, 0.0, -0.0016], [0.1, 0.0, -0.0016], [0.0, 0.08, -0.0016], [0.1, 0.08, 0.0]]
    t, _ = fit_rigid_transform(src, _apply(truth, src))
    assert np.linalg.det(t[:3, :3]) == pytest.approx(1.0)
    assert g.tf_error(t, truth)[0] < 1e-12


def test_planar_fit():
    truth = g.tf_from_xyz_rpy([0.22, -0.04, 0.0216], [0, 0, 0.03])
    src = [[0.005, 0.005, 0], [0.095, 0.005, 0]]
    t, info = fit_planar_transform(src, _apply(truth, src))
    assert g.tf_error(t, truth)[0] < 1e-12 and info["yaw_rad"] == pytest.approx(0.03)


def test_calibrate_fiducials_quality_gate_and_roundtrip(tmp_path):
    truth = g.tf_from_xyz_rpy([0.22, -0.04, 0.0216], [0, 0, 0.01])
    pcb = {"FID1": [0.005, 0.005, 0.0], "FID2": [0.095, 0.005, 0.0], "FID3": [0.005, 0.075, 0.0]}
    meas = {k: (truth @ np.append(v, 1))[:3].tolist() for k, v in pcb.items()}
    cal = calibrate_fiducials("t", pcb, ManualFiducials(meas))
    assert g.tf_error(cal.t_base_pcb, truth)[0] < 1e-12
    path = tmp_path / "cal.yaml"
    cal.save(path)
    back = Calibration.load(path)
    assert np.allclose(back.t_base_pcb, cal.t_base_pcb, atol=1e-11) and back.method == "fiducial"
    # 對應錯誤（FID2 / FID3 互換）→ 殘差超限被拒絕
    swapped = dict(meas, FID2=meas["FID3"], FID3=meas["FID2"])
    with pytest.raises(CalibrationError):
        calibrate_fiducials("t", pcb, ManualFiducials(swapped))
    with pytest.raises(CalibrationError):
        ManualFiducials({"FID1": [0, 0, 0]}).measure(["FID1", "FID2"])


def test_measurement_sources():
    def tip_fk(q):
        return g.tf_from_xyz_rpy([q[0], q[1], 0.02])
    src = ProbeTouchFiducials(tip_fk, {"A": [0.1, 0.2]})
    assert src.measure(["A"])["A"] == pytest.approx([0.1, 0.2, 0.02])
    with pytest.raises(NotImplementedError):
        VisionFiducials().measure(["A"])


def test_pivot_calibration():
    t_true = np.array([0.001, -0.0005, 0.1205])
    pivot = np.array([0.25, 0.01, 0.03])
    tfs = []
    for rpy in ([math.pi, 0, 0], [math.pi - 0.3, 0.2, 0.5], [math.pi + 0.25, -0.2, 1.4], [math.pi, 0.35, -0.8],
                [math.pi - 0.2, -0.3, 2.5]):
        r = g.rpy_to_matrix(*rpy)
        tfs.append(g.make_tf(r, pivot - r @ t_true))
    t, p, info = pivot_calibration(tfs)
    assert t == pytest.approx(t_true, abs=1e-9) and p == pytest.approx(pivot, abs=1e-9)
    with pytest.raises(CalibrationError):
        pivot_calibration(tfs[:3])
    with pytest.raises(CalibrationError):   # 姿態都一樣
        pivot_calibration([tfs[0]] * 4)


def test_frame_chain_pcb_to_tcp():
    """PCB → Base → Flange → TCP：法蘭目標 · T_flange_tip = 針尖目標。"""
    fc = FrameChain(g.tf_from_xyz_rpy([0.22, -0.04, 0.0216], [0, 0, 0.1]), g.tf_from_xyz_rpy([0, 0, 0.12]))
    tg = g.probe_targets(fc.t_base_pcb, [0.05, 0.04, 0], [0, 0, 1], 0.3, -0.0005, 0.025)
    flange = fc.flange_for_tip(tg["stop"])
    assert g.tf_error(fc.tip_for_flange(flange), tg["stop"])[0] < 1e-15
    assert flange[2, 3] == pytest.approx(0.0216 - 0.0005 + 0.12)      # 法蘭在針尖正上方 120 mm
    assert fc.point_in_base([0.05, 0.04, 0]) == pytest.approx(tg["surface"])
    d = fc.describe()
    assert d["flange_T_tcp"]["xyz"] == [0, 0, 0.12]


def test_matrix_to_rpy_roundtrip():
    for rpy in ([0.1, -0.2, 0.3], [math.pi, 0, 0], [0, 0, -2.0]):
        r = g.rpy_to_matrix(*rpy)
        assert g.rotation_error(g.rpy_to_matrix(*matrix_to_rpy(r)), r) < 1e-12


def test_demo_calibration_file_matches_synthetic_truth():
    """config/calib/pcb_demo_fiducial.yaml 由合成量測擬合：位姿應回到 truth（雜訊 20 µm 內）。"""
    import yaml
    cal = Calibration.load(os.path.join(CFG, "calib", "pcb_demo_fiducial.yaml"))
    with open(os.path.join(CFG, "calib", "pcb_demo_measured_synthetic.yaml"), encoding="utf-8") as f:
        m = yaml.safe_load(f)
    assert cal.synthetic and m["synthetic"]
    truth = g.tf_from_xyz_rpy(m["truth"]["xyz"], m["truth"]["rpy"])
    pos, rot = g.tf_error(cal.t_base_pcb, truth)
    assert pos < 1e-4 and rot < 1e-3
    assert cal.quality["rms_m"] < 5e-5
