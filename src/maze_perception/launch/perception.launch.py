"""Perception: ball_tracker (board pose, rectified image and /ball/state from each camera frame),
and the CAD maze map it needs (/maze/map, maze_cad_map) unless with_map:=false. Run from the repo root
(maze_cad_map finds maze_CAD/scripts there).
tracker:=cpp (default) runs the C++ ball_tracker_cpp; tracker:=py the Python ball_tracker.
With the sim:               ros2 launch maze_perception perception.launch.py
On the robot (wall clock):  ros2 launch maze_perception perception.launch.py use_sim_time:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def check_tracker(context):
    value = LaunchConfiguration("tracker").perform(context)
    if value not in ("cpp", "py"):
        raise RuntimeError(f"tracker:={value!r}: use tracker:=cpp (C++ ball_tracker_cpp) or tracker:=py (Python ball_tracker)")


def generate_launch_description():
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true", description="true with the sim, false on the robot"),
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution(
            [FindPackageShare("maze_perception"), "config", "perception.yaml"])),
        DeclareLaunchArgument("image_topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera_info"),
        DeclareLaunchArgument("rectified_rate", default_value="5.0", description="Hz of /perception/board_image; 0 = off"),
        DeclareLaunchArgument("with_map", default_value="true",
                              description="also start maze_cad_map (/maze/map); false if it already runs"),
        DeclareLaunchArgument("level", default_value="L1", description="maze level for maze_cad_map"),
        DeclareLaunchArgument("ball_radius", default_value="0.0",
                              description="m; 0 = perception.yaml's (the sim ball). The real marble: 0.0125 (#19)"),
        DeclareLaunchArgument("tracker", default_value="cpp", description="cpp: ball_tracker_cpp; py: the Python ball_tracker"),
    ]
    cad_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("maze_cad_map"), "launch", "cad_map.launch.py"])),
        launch_arguments={"use_sim_time": LaunchConfiguration("use_sim_time"),
                          "level": LaunchConfiguration("level")}.items(),
        condition=IfCondition(LaunchConfiguration("with_map")),
    )
    params = [{
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        "config": LaunchConfiguration("config"),
        "image_topic": LaunchConfiguration("image_topic"),
        "camera_info_topic": LaunchConfiguration("camera_info_topic"),
        "rectified_rate": ParameterValue(LaunchConfiguration("rectified_rate"), value_type=float),
        "ball_radius": ParameterValue(LaunchConfiguration("ball_radius"), value_type=float),
    }]
    tracker_py = Node(package="maze_perception", executable="ball_tracker", output="screen", parameters=params,
                      condition=LaunchConfigurationEquals("tracker", "py"))
    tracker_cpp = Node(package="maze_perception_cpp", executable="ball_tracker_cpp", output="screen", parameters=params,
                       condition=LaunchConfigurationEquals("tracker", "cpp"))
    return LaunchDescription([*args, OpaqueFunction(function=check_tracker), cad_map, tracker_py, tracker_cpp])
