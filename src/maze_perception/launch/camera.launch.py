"""The C922 on /camera/image_raw and /camera/camera_info (usb_cam), as the sim camera publishes them.
    ros2 launch maze_perception camera.launch.py video_device:=/dev/video2
A few seconds after usb_cam starts, c922_setup.sh locks focus, exposure and white balance and prints the
frame rate (usb_cam resets them at every start, and auto exposure halves 60 fps: docs/perception_lab.md).
exposure:= and gain:= default to the lab's values (RUN_PERCEPTION.md), or to EXPOSURE / GAIN if the shell
has them; the script's own defaults (100 / 100) give 30 fps in that room. The lab's exposure follows the level
(LEVEL_EXPOSURE: 150 on L2, else 125; no level argument here, so 125). FOCUS and WB: the script's defaults,
or the environment. c922_setup:=false skips it.
    ros2 launch maze_perception camera.launch.py video_device:=/dev/video2 exposure:=125 gain:=140
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

SETUP_DELAY = 4.0  # s after the camera process starts: usb_cam has set its own controls by then

# exposure:=auto (the default when the shell has no EXPOSURE) by level. L2's board is darker: at 125 the C922
# drops to 30 fps there, at 150 it keeps ~59 fps (2026-12-08/09). Other levels: 125 (2026-12-06, L1); 150 is
# untested on L1, where 125/140 keep the yellow floor from clipping.
LEVEL_EXPOSURE = {"L2": "150"}
DEFAULT_EXPOSURE = "125"


def exposure_for(exposure, level):
    """The exposure c922_setup.sh gets: an explicit value as given, `auto` by the level."""
    return LEVEL_EXPOSURE.get(level, DEFAULT_EXPOSURE) if exposure == "auto" else exposure


def c922_setup_args():
    """The launch arguments of c922_setup_after (real.launch.py declares the same ones)."""
    return [
        DeclareLaunchArgument("c922_setup", default_value="true",
                              description="run c922_setup.sh once the camera is up (false: leave the camera's controls alone)"),
        DeclareLaunchArgument("exposure", default_value=EnvironmentVariable("EXPOSURE", default_value="auto"),
                              description="c922_setup.sh EXPOSURE, 100 us units, at most 166 for 60 fps; "
                                          "default: $EXPOSURE, else auto: by level, 150 on L2, else 125 (RUN_PERCEPTION.md)"),
        DeclareLaunchArgument("gain", default_value=EnvironmentVariable("GAIN", default_value="140"),
                              description="c922_setup.sh GAIN, 0..255; default: $GAIN, else the lab's 140 (below ~130: 30 fps there)"),
    ]


def c922_setup_after(camera_process, condition):
    """Run c922_setup.sh on `video_device` SETUP_DELAY s after `camera_process` starts (real.launch.py uses it too).

    The arguments are resolved here, when the launch file is processed, not when the timer fires:
    under a scoped include (full_chain.launch.py's GroupAction(scoped=True)) the include's
    launch configurations are gone by then ("launch configuration 'exposure' does not exist")."""
    def resolve(context):
        if not condition.evaluate(context):
            return []
        value = lambda name, default=None: perform_substitutions(  # noqa: E731
            context, [LaunchConfiguration(name, default=default)])
        setup = ExecuteProcess(
            cmd=[perform_substitutions(context, [PathJoinSubstitution(
                     [FindPackagePrefix("maze_perception"), "lib", "maze_perception", "c922_setup.sh"])]),
                 value("video_device")],
            additional_env={"EXPOSURE": exposure_for(value("exposure"), value("level", "")), "GAIN": value("gain")},
            name="c922_setup", output="screen")
        return [RegisterEventHandler(OnProcessStart(
            target_action=camera_process, on_start=[TimerAction(period=SETUP_DELAY, actions=[setup])]))]
    return OpaqueFunction(function=resolve)


def generate_launch_description():
    share = FindPackageShare("maze_perception")
    args = [
        DeclareLaunchArgument("video_device", default_value="/dev/video0",
                              description="the C922's /dev/video* (v4l2-ctl --list-devices)"),
        DeclareLaunchArgument("camera_info_url",
                              default_value=["package://maze_perception/config/c922_calibration.yaml"],
                              description="calibration file (file:///...); default: the C922 calibrated at FOCUS=10; config/c922_nominal.yaml for an uncalibrated camera"),
        *c922_setup_args(),
    ]
    camera = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        namespace="camera",
        name="c922",
        output="screen",
        parameters=[
            PathJoinSubstitution([share, "config", "c922.yaml"]),
            {"video_device": LaunchConfiguration("video_device"),
             "camera_info_url": LaunchConfiguration("camera_info_url")},
        ],
    )
    setup = c922_setup_after(camera, IfCondition(LaunchConfiguration("c922_setup")))
    return LaunchDescription([*args, camera, setup])
