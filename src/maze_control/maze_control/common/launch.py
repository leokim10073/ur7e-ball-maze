"""The launch description the three ball controllers share (pid, lqr, mpc .launch.py)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maze_control.common.config import level_config


def controller_launch(controller):
    """``<controller>_node`` with ``config`` (default: the package's <controller>.yaml) and, when
    ``level`` is given and the level has its own file next to it in the package
    (<controller>.<level>.yaml: only the keys that differ), that file on top."""
    config_dir = os.path.join(get_package_share_directory('maze_control'), 'config')

    def setup(context):
        params = [LaunchConfiguration('config').perform(context)]
        over = level_config(controller, LaunchConfiguration('level').perform(context), config_dir)
        if over:
            params.append(over)
        sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
        return [
            LogInfo(msg=f'{controller} controller parameters: ' + ' + '.join(params)),
            Node(package='maze_control', executable=f'{controller}_node',
                 name=f'maze_{controller}_controller', output='screen',
                 parameters=[*params, {'use_sim_time': sim_time}]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(config_dir, f'{controller}.yaml')),
        DeclareLaunchArgument('level', default_value='',
                              description='maze level (L1, L2): adds <controller>.<level>.yaml if the '
                                          'package has one; empty = config alone'),
        # true in the sim: the 200 ms watchdog then runs on /clock, so a
        # slower-than-real-time sim cannot trip it.
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
