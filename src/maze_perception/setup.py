from glob import glob

from setuptools import find_packages, setup

package_name = "maze_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("lib/" + package_name, glob("scripts/*.sh")),  # ros2 run maze_perception <script>.sh
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "board_tracker = maze_perception.board_node:main",
        "ball_tracker = maze_perception.ball_node:main",
        "replay_bag = maze_perception.replay:main",
        "p6_check = maze_perception.p6_check:main",
        "c922_sweep = maze_perception.c922_sweep:main",
    ]},
    zip_safe=True,
    maintainer="Zhuoren Li",
    maintainer_email="gabriel.li@berkeley.edu",
    description="Overhead-camera perception for the maze: ArUco board pose, rectified board image, ball state.",
    license="MIT",
    tests_require=["pytest"],
)
