"""PCB 探針虛擬工作站：依機型設定啟動官方 MoveIt demo（mock 硬體），TCP 設在探針針尖，
並以加入測點標記的 RViz 設定開啟 RViz。

  ros2 launch pcb_probe probe_sim.launch.py robot:=piper_x [tool:=probe_demo] use_rviz:=true

機型專屬內容（launch 套件 / 檔名 / 參數、TCP 參數名）全部來自 config/robots/<robot>.yaml。
碰撞場景與探針由 probe_task 透過 /apply_planning_scene 套用（不需要另外的節點）。
"""

import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _pcb_probe_modules():
    share = get_package_share_directory("pcb_probe")
    # install/pcb_probe/share/pcb_probe → install/pcb_probe/lib/python3.x/site-packages
    try:
        import pcb_probe.config  # noqa: F401
    except ImportError:
        sys.path.insert(0, os.path.join(share, "..", "..", "lib",
                                        f"python{sys.version_info.major}.{sys.version_info.minor}", "site-packages"))
    from pcb_probe.config import load_robot, load_scene, load_tool
    return load_robot, load_scene, load_tool


def _rviz_config(base_path, scene):
    with open(base_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    vm = cfg.setdefault("Visualization Manager", {})
    vm.setdefault("Displays", []).append({
        "Class": "rviz_default_plugins/MarkerArray",
        "Enabled": True,
        "Name": "PCB probe markers",
        "Namespaces": {},
        "Topic": {"Depth": 5, "Durability Policy": "Transient Local", "History Policy": "Keep Last",
                  "Reliability Policy": "Reliable", "Value": "/pcb_probe/markers"},
        "Value": True,
    })
    for d in vm["Displays"]:
        if d.get("Class") == "moveit_rviz_plugin/MotionPlanning":
            d.setdefault("Planned Path", {})["Loop Animation"] = False
            d["Planned Path"]["Show Robot Visual"] = False
            # 探針演示不需要互動目標標記（可在 RViz 勾回 Query Goal State）；機器人不透明以便看清探針
            d.setdefault("Planning Request", {})["Query Goal State"] = False
            d.setdefault("Scene Robot", {})["Robot Alpha"] = 1.0
    # 視角：從側前方看 PCB，接近 / 回撤的垂直運動最清楚
    c = scene.t_base_pcb[:3, 3] + scene.t_base_pcb[:3, :3] @ [scene.board_size[0] / 2, scene.board_size[1] / 2, 0]
    view = vm.setdefault("Views", {}).setdefault("Current", {})
    view.update({"Class": "rviz_default_plugins/Orbit", "Distance": 0.95,
                 "Focal Point": {"X": float(c[0]) * 0.5, "Y": float(c[1]), "Z": 0.13},
                 "Pitch": 0.35, "Yaw": 1.15, "Target Frame": "<Fixed Frame>"})
    cfg.setdefault("Window Geometry", {}).update({"Width": 1600, "Height": 900})
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".rviz", prefix="pcb_probe_", delete=False)
    yaml.safe_dump(cfg, tmp, allow_unicode=True, sort_keys=False)
    tmp.close()
    return tmp.name


def _launch(context):
    load_robot, load_scene, load_tool = _pcb_probe_modules()
    robot = load_robot(LaunchConfiguration("robot").perform(context))
    tool = load_tool(LaunchConfiguration("tool").perform(context) or robot.default_tool)
    scene = load_scene(LaunchConfiguration("scene").perform(context))
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() in ("1", "true", "yes")

    lcfg = robot.launch
    args = {k: str(v) for k, v in (lcfg.get("args") or {}).items()}
    if robot.tcp_mode == "launch_arg":
        args[robot.tcp_launch_arg] = tool.tcp_offset_arg()
    rv = lcfg.get("rviz") or {}
    if rv.get("use_rviz_arg"):
        args[rv["use_rviz_arg"]] = "false"
    base_launch = os.path.join(get_package_share_directory(lcfg["package"]), lcfg["file"])
    actions = [
        LogInfo(msg=f"[pcb_probe] 機型 {robot.name}：{base_launch} {args}"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(base_launch), launch_arguments=args.items()),
    ]
    if use_rviz and rv:
        share = get_package_share_directory(rv["package"])
        rviz_args = dict(args)
        rviz_args["rviz_config"] = _rviz_config(os.path.join(share, rv["config"]), scene)
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, rv["file"])),
                                                launch_arguments=rviz_args.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="piper_x", description="config/robots/<robot>.yaml"),
        DeclareLaunchArgument("tool", default_value="", description="config/tools/<tool>.yaml（空 = 機型設定的 default_tool）"),
        DeclareLaunchArgument("scene", default_value="pcb_demo", description="config/scenes/<scene>.yaml（RViz 視角用）"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        OpaqueFunction(function=_launch),
    ])
