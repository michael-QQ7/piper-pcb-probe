"""檢視「官方機械臂 URDF + 探針工具 Xacro」：robot_state_publisher + joint_state_publisher(_gui) + RViz。

  ros2 launch pcb_probe probe_tool_view.launch.py [robot:=piper_x] [tool:=probe_v1_assumed] [gui:=true] [use_rviz:=true]

不啟動 MoveIt、不連真機。RViz 顯示 RobotModel（含探針 visual）與 TF（probe_mount / probe_tool / probe_tip / probe_tcp）；
可在 joint_state_publisher_gui 拖動關節觀察探針姿態。與 MoveIt 演示（sim.sh --probe）不要同時執行（兩者都發布 TF）。
"""

import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    share = get_package_share_directory("pcb_probe")
    try:
        from pcb_probe.config import load_robot, load_tool
    except ImportError:
        sys.path.insert(0, os.path.join(share, "..", "..", "lib",
                                        f"python{sys.version_info.major}.{sys.version_info.minor}", "site-packages"))
        from pcb_probe.config import load_robot, load_tool
    import xacro

    robot = load_robot(LaunchConfiguration("robot").perform(context))
    tool = load_tool(LaunchConfiguration("tool").perform(context))
    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes")
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() in ("1", "true", "yes")
    doc = xacro.process_file(os.path.join(share, "urdf", "arm_with_probe.urdf.xacro"), mappings={
        "arm_type": robot.description.get("xacro_arm_type", robot.name), "flange": robot.flange_link,
        "tool_file": tool.path})
    desc = doc.toxml()
    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc}], output="screen"),
        Node(package="joint_state_publisher_gui" if gui else "joint_state_publisher",
             executable="joint_state_publisher_gui" if gui else "joint_state_publisher", output="screen"),
    ]
    if use_rviz:
        cfg = {"Visualization Manager": {
            "Global Options": {"Fixed Frame": robot.base_frame, "Background Color": "48; 48; 48"},
            "Displays": [
                {"Class": "rviz_default_plugins/Grid", "Name": "Grid", "Enabled": True, "Cell Size": 0.05},
                {"Class": "rviz_default_plugins/RobotModel", "Name": "RobotModel", "Enabled": True,
                 "Description Topic": {"Value": "/robot_description", "Durability Policy": "Transient Local"}},
                {"Class": "rviz_default_plugins/TF", "Name": "TF", "Enabled": True, "Marker Scale": 0.15,
                 "Show Names": True},
            ],
            "Views": {"Current": {"Class": "rviz_default_plugins/Orbit", "Distance": 0.8,
                                  "Focal Point": {"X": 0.15, "Y": 0.0, "Z": 0.2}, "Pitch": 0.4, "Yaw": 0.9}},
        }}
        tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".rviz", prefix="pcb_probe_tool_", delete=False)
        yaml.safe_dump(cfg, tmp)
        tmp.close()
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", tmp.name], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="piper_x"),
        DeclareLaunchArgument("tool", default_value="probe_v1_assumed"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        OpaqueFunction(function=_launch),
    ])
