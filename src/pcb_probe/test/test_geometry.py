"""純幾何與設定檔單元測試（不需要 ROS 節點）：python3 -m pytest src/pcb_probe/test"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
os.environ.setdefault("PCB_PROBE_CONFIG_DIR", os.path.join(os.path.dirname(__file__), "..", "config"))

from pcb_probe import geometry as g  # noqa: E402
from pcb_probe.config import ConfigError, load_robot, load_scene, load_task, load_tool, validate_test_point  # noqa: E402


def test_quat_roundtrip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        r = g.rpy_to_matrix(*rng.uniform(-math.pi, math.pi, 3))
        assert g.rotation_error(r, g.quat_to_matrix(g.matrix_to_quat(r))) < 1e-9


def test_inv_tf():
    t = g.tf_from_xyz_rpy([0.1, -0.2, 0.3], [0.3, -0.5, 1.2])
    assert np.allclose(t @ g.inv_tf(t), np.eye(4))


@pytest.mark.parametrize("yaw", [0.0, 0.7, math.pi])
def test_probe_targets_flat_board(yaw):
    t_pcb = g.tf_from_xyz_rpy([0.22, -0.04, 0.0216])
    tg = g.probe_targets(t_pcb, [0.05, 0.04, 0.0], [0, 0, 1], yaw, 0.002, 0.04)
    assert np.allclose(tg["surface"], [0.27, 0.0, 0.0216])
    assert np.allclose(tg["stop"][:3, 3], [0.27, 0.0, 0.0236])
    assert np.allclose(tg["hover"][:3, 3], [0.27, 0.0, 0.0636])
    # 探針 z 軸朝下（-n），姿態為正交右手系
    r = tg["stop"][:3, :3]
    assert np.allclose(r[:, 2], [0, 0, -1])
    assert np.allclose(r.T @ r, np.eye(3)) and np.linalg.det(r) > 0
    # 直線接近：hover → stop 方向 = -n
    d = tg["stop"][:3, 3] - tg["hover"][:3, 3]
    assert np.allclose(d / np.linalg.norm(d), -tg["normal"])


def test_probe_targets_tilted_board():
    t_pcb = g.tf_from_xyz_rpy([0.3, 0.0, 0.05], [0.0, 0.3, 0.2])
    tg = g.probe_targets(t_pcb, [0.01, 0.02, 0.0], [0, 0, 1], 0.0, 0.002, 0.04)
    n_expected = t_pcb[:3, 2]
    assert np.allclose(tg["normal"], n_expected)
    assert np.allclose(tg["stop"][:3, 2], -n_expected)
    assert abs(np.dot(tg["hover"][:3, 3] - tg["surface"], n_expected) - 0.042) < 1e-12


def test_reverse_samples():
    t, p, v, a = g.reverse_samples([0.0, 1.0, 3.0], [[0.0], [1.0], [2.0]], [[0.0], [1.0], [0.0]], [[1.0], [0.0], [-1.0]])
    assert t == [0.0, 2.0, 3.0]
    assert p == [[2.0], [1.0], [0.0]]
    assert v == [[-0.0], [-1.0], [-0.0]]
    assert a == [[-1.0], [0.0], [1.0]]


def test_line_metrics():
    assert abs(g.point_line_distance([0, 1, 0], [0, 0, 0], [1, 0, 0]) - 1.0) < 1e-12
    assert abs(g.progress_along([0.25, 3, 0], [0, 0, 0], [1, 0, 0]) - 0.25) < 1e-12


def test_configs_load():
    robot = load_robot("piper_x")
    assert robot.planning_group == "arm" and robot.flange_link == "link6"
    tool = load_tool("probe_demo")
    assert tool.tcp_offset_arg() == "[0.000000, 0.000000, 0.110000, 0.000000, 0.000000, 0.000000]"
    assert abs(tool.segments[-1].z_to - tool.tip_xyz_rpy[2]) < 1e-12  # 針頭末端 = 針尖
    task = load_task("single_point")
    assert task["approach"]["standoff_gap"] > 0
    for variant in ("nominal", "blocked", "far_board"):
        scene = load_scene("pcb_demo", variant)
        for tp in scene.test_points.values():
            assert validate_test_point(scene, tp) is None
    blocked = load_scene("pcb_demo", "blocked")
    assert "wc_obstacle_bridge" in [o.id for o in blocked.objects]
    with pytest.raises(ConfigError):
        load_scene("pcb_demo", "no_such_variant")


@pytest.mark.parametrize("name", ["piper", "piper_x", "piper_l", "piper_h", "airbot_play"])
def test_robot_profiles(name):
    robot = load_robot(name)
    tool = load_tool(robot.default_tool)
    assert len(robot.joint_names) == 6 and robot.planning_group and robot.ik_link and robot.flange_link
    assert robot.launch.get("package") and robot.launch.get("file")
    if robot.tcp_mode == "launch_arg":
        assert robot.tcp_launch_arg
    assert abs(tool.segments[-1].z_to - tool.tip_xyz_rpy[2]) < 1e-12
