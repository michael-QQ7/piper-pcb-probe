"""探針 URDF/Xacro 一致性（需要 ROS 2 的 xacro 與已編譯的工作空間；沒有時自動略過）。

  1. 官方 piper_x URDF + 探針巨集展開後：base→probe_tcp = base→link6 · T_flange_tip（工具 YAML）
  2. probe_tool / probe_tip 的 collision 圓柱 = YAML segments / compliant_tip（與 MoveIt 附著物件同源）
  3. 官方 MoveIt URDF（agx_arm.urdf.xacro，tcp_offset = 工具 tip）的 tcp_link = 探針 URDF 的 probe_tcp
"""

import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from pcb_probe import geometry as g
from pcb_probe.config import load_robot, load_tool

xacro = pytest.importorskip("xacro")
try:
    from ament_index_python.packages import get_package_share_directory
    SHARE = get_package_share_directory("pcb_probe")
    DESC = get_package_share_directory("agx_arm_description")
    MOVEIT = get_package_share_directory("agx_arm_moveit")
except Exception:  # noqa: BLE001
    pytest.skip("需要已編譯並 source 的工作空間（pcb_probe、agx_arm_description、agx_arm_moveit）",
                allow_module_level=True)

TOOLS = ["probe_v1_assumed", "probe_demo"]


def _urdf(tool):
    profile = load_robot("piper_x")
    return xacro.process_file(os.path.join(SHARE, "urdf", "arm_with_probe.urdf.xacro"), mappings={
        "arm_type": profile.description["xacro_arm_type"], "flange": profile.flange_link,
        "tool_file": tool.path}).toxml(), profile


@pytest.mark.parametrize("tool_name", TOOLS)
def test_probe_tcp_chain(tool_name):
    tool = load_tool(tool_name)
    xml, profile = _urdf(tool)
    to_tcp = g.UrdfChain(xml, profile.base_frame, "probe_tcp")
    to_flange = g.UrdfChain(xml, profile.base_frame, profile.flange_link)
    rng = np.random.default_rng(4)
    for _ in range(20):
        q = {n: float(rng.uniform(*to_flange.limits[n])) for n in profile.joint_names}
        a = to_tcp.fk(q)
        b = to_flange.fk(q) @ tool.t_flange_tip
        assert g.tf_error(a, b)[0] < 1e-12 and g.tf_error(a, b)[1] < 1e-12


@pytest.mark.parametrize("tool_name", TOOLS)
def test_collision_geometry_matches_yaml(tool_name):
    tool = load_tool(tool_name)
    xml, _ = _urdf(tool)
    root = ET.fromstring(xml)
    link = root.find("link[@name='probe_tool']")
    cols = link.findall("collision")
    assert len(cols) == len(tool.segments)
    for c, s in zip(cols, tool.segments):
        cyl = c.find("geometry/cylinder")
        z = float(c.find("origin").get("xyz").split()[2])
        assert float(cyl.get("radius")) == pytest.approx(s.radius)
        assert float(cyl.get("length")) == pytest.approx(s.z_to - s.z_from)
        assert z == pytest.approx((s.z_from + s.z_to) / 2)
    tip = root.find("link[@name='probe_tip']")
    if tool.compliant_tip is None:
        assert tip is None
    else:
        cyl = tip.find("collision/geometry/cylinder")
        assert float(cyl.get("radius")) == pytest.approx(tool.compliant_tip.radius)
        assert float(cyl.get("length")) == pytest.approx(tool.compliant_tip.length)


def test_moveit_tcp_link_equals_probe_tcp():
    tool = load_tool("probe_v1_assumed")
    xml, profile = _urdf(tool)
    tip = tool.tip_xyz_rpy
    moveit_xml = xacro.process_file(os.path.join(MOVEIT, "config", "agx_arm.urdf.xacro"), mappings={
        "arm_type": profile.description["xacro_arm_type"], "effector_type": "none",
        "tcp_offset_xyz": " ".join(str(v) for v in tip[:3]),
        "tcp_offset_rpy": " ".join(str(v) for v in tip[3:])}).toxml()
    a = g.UrdfChain(xml, profile.base_frame, "probe_tcp")
    b = g.UrdfChain(moveit_xml, profile.base_frame, profile.ik_link)
    rng = np.random.default_rng(5)
    for _ in range(20):
        q = {n: float(rng.uniform(*a.limits[n])) for n in profile.joint_names}
        assert g.tf_error(a.fk(q), b.fk(q))[0] < 1e-12
