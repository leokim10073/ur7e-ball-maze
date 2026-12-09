"""The whole chain in one launch: camera -> perception (+ CAD map) -> planner -> ball controller ->
tilt_control -> arm, in the MuJoCo sim or on the UR7e. Run from the repo root (maze_cad_map reads
maze_CAD/scripts there). It includes the packages' own launch files, so each stays usable alone.

    ros2 launch maze_bringup full_chain.launch.py                          # sim, PID, L1
    ros2 launch maze_bringup full_chain.launch.py controller:=mpc viewer:=false
    ros2 launch maze_bringup full_chain.launch.py sim:=false controller:=pid \\
        video_device:=/dev/video2 \\
        tilt_params:=/path/to/tilt_control_real.yaml

Order (each step waits for the one before, so nothing commands an arm that is not ready):
  1. sim:=true: the sim (its camera on) and its start-up reset, /sim/reset_done.
     sim:=false: the C922 (usb_cam). The UR driver is NOT started here: start it first, with the
     External Control program running on the pendant (docs/real_robot_test_plan.md).
  2. Perception (ball_tracker + maze_cad_map) and tilt_control. On the robot with tracker:=cpp (default)
     the camera and perception are one container from real.launch.py, started in step 1; tracker:=py keeps
     usb_cam and the Python ball_tracker as separate processes. tilt_control checks the home pose
     and switches to forward_velocity_controller itself.
  3. Once forward_velocity_controller is active: the planner, the ball controller and run_report
     (not with controller:=none, for tilt_probe and the lab's open-loop stages).

The ball controller's config: <controller>.yaml (pid, lqr, mpc), the same in the sim and on the robot;
mpc needs casadi. A level's own values go on top of it when maze_control/config has
<controller>.<level>.yaml (lqr.L2.yaml: only the keys that differ). controller_config:=<file> replaces
both: that file alone is what runs.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = ("pid", "lqr", "mpc", "none")
TRACKERS = ("cpp", "py")

# Waits for the sim's latched start-up reset (std_msgs/Empty, transient local).
WAIT_RESET = ("ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable "
              "/sim/reset_done std_msgs/msg/Empty > /dev/null")
# Waits until tilt_control has switched the arm to the velocity controller (it does so after its
# home check). Rows are `name  type  state`; `inactive` must not match, hence the whitespace before `active`.
# list_controllers colors the state, so strip the ANSI codes first.
WAIT_VELOCITY = ("until timeout 10 ros2 control list_controllers 2>/dev/null | sed 's/\\x1b\\[[0-9;]*m//g' | "
                 "grep -Eq '^forward_velocity_controller\\s+\\S+\\s+active'; do sleep 0.5; done")


def _launch(pkg, name, args):
    """Include a package's launch file in its own scope: several of them declare `config`
    (sim.yaml, perception.yaml, the controller's YAML), which would otherwise leak into each other."""
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), "launch", name])),
        launch_arguments=list(args.items()))])


def _share(pkg, *parts):
    return PathJoinSubstitution([FindPackageShare(pkg), *parts])


def _setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        "sim", "controller", "controller_config", "level", "ball_radius", "viewer", "sim_config",
        "video_device", "camera_info_url", "tracker", "tilt_params", "report", "label", "exit_after_run")}
    sim = cfg["sim"].lower() == "true"
    controller = cfg["controller"].lower()
    if controller not in CONTROLLERS:
        raise RuntimeError(f"controller:={controller}: use one of {', '.join(CONTROLLERS)}")
    tracker = cfg["tracker"].lower()
    if tracker not in TRACKERS:
        raise RuntimeError(f"tracker:={tracker}: use one of {', '.join(TRACKERS)}")
    t = "true" if sim else "false"

    ctrl_cfg = cfg["controller_config"]
    ctrl_args = {"use_sim_time": t, "config": ctrl_cfg}
    ctrl_used = ctrl_cfg  # for the log and the report: the level's file when there is one
    if not ctrl_cfg:
        ctrl_cfg = _share("maze_control", "config", f"{controller}.yaml").perform(context)
        level_cfg = _share("maze_control", "config", f"{controller}.{cfg['level']}.yaml").perform(context)
        ctrl_args = {"use_sim_time": t, "config": ctrl_cfg, "level": cfg["level"]}  # <controller>.launch.py adds it
        ctrl_used = level_cfg if os.path.isfile(level_cfg) else ctrl_cfg
    tilt_params = cfg["tilt_params"] or _share("maze_arm_control", "config", "tilt_control.yaml").perform(context)

    # 1. the sim, or the real camera
    first = []
    if sim:
        sim_args = {"viewer": cfg["viewer"], "camera": "true", "level": cfg["level"]}
        if cfg["sim_config"]:
            sim_args["config"] = cfg["sim_config"]
        first.append(_launch("maze_sim_bringup", "sim.launch.py", sim_args))
    elif tracker == "cpp":
        # the layout that was measured: usb_cam and the C++ tracker in one container (intra-process),
        # plus the CAD map. real.launch.py is camera + perception, so perception is not started again below.
        first.append(_launch("maze_perception", "real.launch.py", {
            "video_device": cfg["video_device"], "camera_info_url": cfg["camera_info_url"],
            "level": cfg["level"], "ball_radius": cfg["ball_radius"], "tracker": "cpp",
            "config": _share("maze_perception", "config", "perception_real.yaml").perform(context)}))
    else:  # tracker:=py: the old layout, the camera as its own process and the Python ball_tracker
        first.append(_launch("maze_perception", "camera.launch.py", {
            "video_device": cfg["video_device"], "camera_info_url": cfg["camera_info_url"]}))

    # 2. perception and tilt control
    tilt = _launch("maze_arm_control", "tilt_control.launch.py", {"use_sim_time": t, "params_file": tilt_params})
    second = [tilt]
    if sim or tracker == "py":
        second.insert(0, _launch("maze_perception", "perception.launch.py", {
            "use_sim_time": t, "level": cfg["level"], "ball_radius": cfg["ball_radius"], "tracker": tracker,
            "config": _share("maze_perception", "config",
                             "perception.yaml" if sim else "perception_real.yaml").perform(context)}))
    if controller == "none":  # tilt_control without a ball controller: for tilt_probe and the lab stages
        return [*first, *_after_reset(sim, second)]

    # 3. planner, ball controller, report
    third = [
        LogInfo(msg="forward_velocity_controller is active: starting the planner and the "
                    f"{controller} controller ({ctrl_used})"),
        _launch("maze_planning", "planner.launch.py", {"use_sim_time": t}),
        _launch("maze_control", f"{controller}.launch.py", ctrl_args),
    ]
    if cfg["report"].lower() == "true":
        third.append(Node(package="maze_bringup", executable="run_report", output="screen",
                          parameters=[{"use_sim_time": sim, "label": cfg["label"] or f"{controller}_{cfg['level']}",
                                       "level": cfg["level"], "ball_radius": float(cfg["ball_radius"]),
                                       "platform": "sim" if sim else "robot", "controller": controller,
                                       "controller_config": ctrl_used}],
                          on_exit=Shutdown() if cfg["exit_after_run"].lower() == "true" else None))

    wait_velocity = ExecuteProcess(cmd=["bash", "-c", WAIT_VELOCITY], name="wait_velocity_controller")
    after_velocity = RegisterEventHandler(OnProcessExit(target_action=wait_velocity, on_exit=third))
    return [*first, *_after_reset(sim, [*second, wait_velocity, after_velocity])]


def _after_reset(sim, actions):
    """In the sim, start `actions` once the start-up reset is done; on the robot, now."""
    if not sim:
        return actions
    wait_reset = ExecuteProcess(cmd=["bash", "-c", WAIT_RESET], name="wait_sim_reset")
    return [wait_reset, RegisterEventHandler(OnProcessExit(
        target_action=wait_reset,
        on_exit=[LogInfo(msg="/sim/reset_done: starting perception and tilt_control"), *actions]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true",
                              description="true: MuJoCo sim; false: the UR7e and the C922"),
        DeclareLaunchArgument("controller", default_value="pid",
                              description="pid | lqr | mpc | none (tilt_control only, for tilt_probe)"),
        DeclareLaunchArgument("controller_config", default_value="",
                              description="ball controller YAML, used alone; empty = <controller>.yaml "
                                          "plus <controller>.<level>.yaml if the level has one"),
        DeclareLaunchArgument("level", default_value="L1", description="maze level (maze_CAD/scripts/levels.py)"),
        DeclareLaunchArgument("ball_radius", default_value="0.0125", description="m; the 25 mm marble (#19)"),
        DeclareLaunchArgument("tilt_params", default_value="",
                              description="tilt_control YAML; empty = the package's (sim home pose). "
                                          "On the robot: a copy with the real home_joints and speed_scaling"),
        DeclareLaunchArgument("report", default_value="true", description="start run_report for this run"),
        DeclareLaunchArgument("exit_after_run", default_value="false",
                              description="end the whole launch when run_report ends (goal or timeout): batch runs"),
        DeclareLaunchArgument("label", default_value="", description="run_report label; empty = <controller>_<level>"),
        # sim only
        DeclareLaunchArgument("viewer", default_value="true", description="sim: open the MuJoCo viewer"),
        DeclareLaunchArgument("sim_config", default_value="", description="sim: sim.yaml; empty = the package's"),
        # robot only
        DeclareLaunchArgument("video_device", default_value="/dev/video0", description="robot: the C922's /dev/video*"),
        DeclareLaunchArgument("tracker", default_value="cpp",
                              description="cpp | py. Robot: cpp = usb_cam and the C++ tracker in one container "
                                          "(real.launch.py); py = usb_cam as its own process and the Python ball_tracker"),
        DeclareLaunchArgument("camera_info_url",
                              default_value="package://maze_perception/config/c922_calibration.yaml",
                              description="robot: calibration file (file:///...); default: the committed C922 calibration"),
        OpaqueFunction(function=_setup),
    ])
