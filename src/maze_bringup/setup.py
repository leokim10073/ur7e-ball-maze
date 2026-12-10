from glob import glob

from setuptools import find_packages, setup

package_name = "maze_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "run_report = maze_bringup.run_report:main",
        "tilt_probe = maze_bringup.tilt_probe:main",
        "batch_sim = maze_bringup.batch_sim:main",
        "batch_summary = maze_bringup.batch_log:main",
        "vibration_report = maze_bringup.vibration_report:main",
        "bag_vibration = maze_bringup.bag_vibration:main",
        "replay_check = maze_bringup.replay_check:main",
        "video_shake = maze_bringup.video_shake:main",
    ]},
    zip_safe=True,
    maintainer="Leo Chen",
    maintainer_email="leotcchen@berkeley.edu",
    description="One launch for the whole chain, in the sim or on the robot, a per-run report and batch runs.",
    license="MIT",
    tests_require=["pytest"],
)
