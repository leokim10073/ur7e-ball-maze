"""Perception on the real camera, in one command (P6, docs/perception_lab.md), on the wall clock. Run from the repo root.
tracker:=cpp (default): usb_cam and the C++ BallTracker are components of one container (perception_container),
so there is no DDS serialization of the 2.7 MB frames when only the tracker subscribes (one in-process copy; an outside subscriber such as p6_check, rqt or record.sh brings DDS back); the CAD maze map is its own process.
tracker:=py: today's layout, the C922 (camera.launch.py) and the Python ball_tracker (perception.launch.py).
    ros2 launch maze_perception real.launch.py video_device:=/dev/video2 ball_radius:=0.0125
    ros2 launch maze_perception real.launch.py config:=$HOME/perception_test.yaml   # a trial config
Either way c922_setup.sh runs a few seconds after the camera starts (camera.launch.py; c922_setup:=false skips it);
exposure:= and gain:= default to the lab's values, or to EXPOSURE / GAIN from the shell: exposure by level (150 on L2,
else 125), gain 140.
"""

import importlib.util
from pathlib import Path


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _camera_launch():
    """camera.launch.py, next to this file, as a module (launch files are not importable by name)."""
    spec = importlib.util.spec_from_file_location("camera_launch", Path(__file__).with_name("camera.launch.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def check_tracker(context):
    value = LaunchConfiguration("tracker").perform(context)
    if value not in ("cpp", "py"):
        raise RuntimeError(f"tracker:={value!r}: use tracker:=cpp (C++ container) or tracker:=py (Python ball_tracker)")


def generate_launch_description():
    share = FindPackageShare("maze_perception")
    camera_launch = _camera_launch()
    args = [
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_info_url",
                              default_value=["package://maze_perception/config/c922_calibration.yaml"]),
        DeclareLaunchArgument("ball_radius", default_value="0.0125", description="m; the 25 mm marble (#19)"),
        DeclareLaunchArgument("level", default_value="L1"),
        DeclareLaunchArgument("rectified_rate", default_value="5.0"),
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([share, "config", "perception_real.yaml"]),
                              description="perception config for board_tracker and ball_tracker "
                                          "(default perception_real.yaml: the real board's marker size and fit limit)"),
        DeclareLaunchArgument("container", default_value="component_container_isolated",
                              description="component_container_isolated (default; a thread per component) | component_container_mt | component_container (single thread: halves the frame rate, usb_cam's blocking grab starves the tracker)"),
        DeclareLaunchArgument("tracker", default_value="cpp",
                              description="cpp: usb_cam + C++ tracker in one container; py: separate Python ball_tracker"),
        *camera_launch.c922_setup_args(),
    ]
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "camera.launch.py"])),
        launch_arguments={"video_device": LaunchConfiguration("video_device"),
                          "camera_info_url": LaunchConfiguration("camera_info_url"),
                          **{k: LaunchConfiguration(k) for k in ("c922_setup", "exposure", "gain")}}.items(),
        condition=LaunchConfigurationEquals("tracker", "py"),
    )
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "perception.launch.py"])),
        launch_arguments={"use_sim_time": "false", "ball_radius": LaunchConfiguration("ball_radius"),
                          "level": LaunchConfiguration("level"), "config": LaunchConfiguration("config"),
                          "rectified_rate": LaunchConfiguration("rectified_rate"),
                          "tracker": "py"}.items(),
        condition=LaunchConfigurationEquals("tracker", "py"),
    )
    container = ComposableNodeContainer(
        name="perception_container",
        namespace="",
        package="rclcpp_components",
        executable=LaunchConfiguration("container"),
        output="screen",
        composable_node_descriptions=[
            ComposableNode(
                package="usb_cam",
                plugin="usb_cam::UsbCamNode",
                namespace="camera",
                name="c922",
                parameters=[
                    PathJoinSubstitution([share, "config", "c922.yaml"]),
                    {"video_device": LaunchConfiguration("video_device"),
                     "camera_info_url": LaunchConfiguration("camera_info_url")},
                ],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                package="maze_perception_cpp",
                plugin="maze_perception_cpp::BallTracker",
                name="ball_tracker",
                parameters=[{
                    "use_sim_time": False,
                    "config": LaunchConfiguration("config"),
                    "rectified_rate": ParameterValue(LaunchConfiguration("rectified_rate"), value_type=float),
                    "ball_radius": ParameterValue(LaunchConfiguration("ball_radius"), value_type=float),
                }],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ],
        condition=LaunchConfigurationEquals("tracker", "cpp"),
    )
    cad_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("maze_cad_map"), "launch", "cad_map.launch.py"])),
        launch_arguments={"use_sim_time": "false", "level": LaunchConfiguration("level")}.items(),
        condition=LaunchConfigurationEquals("tracker", "cpp"),
    )
    # tracker:=py gets the setup from camera.launch.py; here it follows the container that holds usb_cam
    setup = camera_launch.c922_setup_after(container, IfCondition(PythonExpression([
        "'", LaunchConfiguration("tracker"), "' == 'cpp' and '", LaunchConfiguration("c922_setup"),
        "'.lower() in ('true', '1')"])))
    return LaunchDescription([*args, OpaqueFunction(function=check_tracker), camera, perception, container, cad_map,
                              setup])
