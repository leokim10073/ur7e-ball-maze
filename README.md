# UR7e ball-in-maze

This repository holds two course projects on one system, a ball rolled through a maze on a board that a UR7e tilts:

- **EECS C106A / C206A final project** (most of this README): the full pipeline, in simulation and on the robot.
- **ME C231A final project**: a simulation study of MPC design choices on the same system. See [C231A MPC design study](#c231a-mpc-design-study).

A UR7e holds a maze board by its edge and tilts it to roll a ball from start to goal as fast as possible without dropping it into a hole. An overhead webcam tracks the board and the ball, a planner finds the route, and one of three ball controllers (PID, LQR, MPC) turns it into board tilt. The whole pipeline is developed in a MuJoCo simulation behind the same ROS 2 interface as the robot, so the same code runs on both.

![PID, LQR and MPC each rolling the ball through the L1 maze on the robot](docs/media/robot_L1.gif)

*On the robot, maze L1, 2026-12-09, real time: one run each of PID, LQR and MPC, from the overhead camera. Cyan is the planned path, yellow the ball's last 2 s, green the tracked ball.*

## How it works

![Pipeline: camera, perception, planner, ball control, arm control, UR7e](docs/figures/report/pipeline_architecture.png)

| Step | Package | What it does |
|---|---|---|
| Maze map | [`maze_cad_map`](src/maze_cad_map/README.md) | Publishes walls, holes, start and goal from the CAD. The camera never maps the maze |
| Perception | [`maze_perception`, `maze_perception_cpp`](src/maze_perception/README.md) | Board pose from four ArUco markers, ball position, Kalman-filtered ball state per camera frame |
| Planning | [`maze_planning`](src/maze_planning/README.md) | Grid route with wall clearance, corridors, replanning when the ball leaves them |
| Ball control | [`maze_control`](src/maze_control/README.md) | PID, LQR or MPC: ball state and route in, board tilt command out, 60 Hz |
| Arm control | [`maze_arm_control`](src/maze_arm_control/README.md) | Tilts the board about its own center with joint velocities, 500 Hz, with a watchdog |
| Simulation | [`maze_sim_bringup`, `maze_sim_description`, `maze_sim_nodes`](src/maze_sim_bringup/README.md) | MuJoCo scene of the arm, gripper, board and camera on the lab robot's topics |
| Bringup | [`maze_bringup`](src/maze_bringup/README.md) | One launch for the whole chain, run reports, batch runs, tilt probe |

Also in `src/`: `maze_interfaces` (the messages), `maze_arm` (Python forward kinematics, the reference for the C++ one) and `usb_cam` (vendored camera driver). The messages, frames, rates and failure rules between the modules are in [`docs/interfaces.md`](docs/interfaces.md). The board itself is in [`maze_CAD/`](maze_CAD/README.md).

## Results

The same controller, planner, perception and arm code ran in the sim and on the robot, on both maze levels, with all three controllers.

**On the robot (2026-12-09).** All three controllers reached the goal in all 20 recorded runs.

| Level | Controller | Goal | Time median (s) | Time range (s) |
|---|---|---|---|---|
| L1 | PID | 3/3 | 8.6 | 8.3–10.6 |
| L1 | LQR | 4/4 | 10.4 | 10.1–10.8 |
| L1 | MPC | 3/3 | 11.2 | 11.0–11.9 |
| L2 | PID | 3/3 | 13.6 | 12.6–13.8 |
| L2 | LQR | 3/3 | 20.1 | 16.8–22.0 |
| L2 | MPC | 4/4 | 15.9 | 13.1–20.0 |

Time to goal from each run's `summary.yaml` in [`docs/data/stage5_2026-12-09/`](docs/data/stage5_2026-12-09/README.md). The controllers ran with different reference speeds and got different amounts of tuning, so this does not rank the methods in general. What the comparison and the board vibration analyses found is on one page: [`FINDINGS.md`](docs/data/stage5_2026-12-09/FINDINGS.md).

![PID, LQR and MPC each rolling the ball through the L2 maze on the robot](docs/media/robot_L2.gif)

*Maze L2 on the robot: one run each, real time.*

**In the sim (2026-12-10).** 5 runs per controller, ball start moved by up to 3 mm:

| Level | Controller | Goal | Time mean ± std (s) | Wall hits / run |
|---|---|---|---|---|
| L1 | PID | 5/5 | 8.20 ± 0.08 | 3.6 |
| L1 | LQR | 5/5 | 8.02 ± 0.13 | 1.0 |
| L1 | MPC | 5/5 | 7.49 ± 0.38 | 0.0 |
| L2 | PID | 4/5 | 15.80 ± 2.46 | 14.6 |
| L2 | LQR | 5/5 | 12.82 ± 1.05 | 4.8 |
| L2 | MPC | 5/5 | 11.64 ± 0.33 | 0.6 |

From [`docs/data/sim_2026-12-10_main/`](docs/data/sim_2026-12-10_main/README.md), which also compares these runs with the robot's.

**Sim against robot.** The ball paths of every run, sim on top and robot below, one column per controller:

![L1: ball paths in the sim and on the robot, per controller, on the maze map](docs/figures/sim-vs-robot/sim-vs-robot-l1-paths.png)

![L2: ball paths in the sim and on the robot, per controller, on the maze map](docs/figures/sim-vs-robot/sim-vs-robot-l2-paths.png)

*Drawn by [`sim_vs_robot_paths.py`](src/maze_bringup/scripts/stage5_figs/sim_vs_robot_paths.py) from the two data sets above.*

![Median time to goal and wall contacts per run, sim against robot, per controller and level](docs/figures/report/ball_control/slide2_sim_vs_robot.png)

*The same comparison in numbers, sim hatched and robot filled: the PID takes about as long on both, the LQR and the MPC take 1.3 to 1.6 times as long on the robot, and every controller touches the walls more there.*

## C231A MPC design study

A separate final project for ME C231A by Steven Wu and Leo Chen, on the same system: *Model Predictive Control for a Ball in a Maze: Feasibility, Tracking, and Robustness*. It asks how five choices in a linear MPC change how often the ball leaves its intended route: the terminal cost and set, soft corridor constraints, a disturbance estimate (offset-free MPC), constraint tightening (tube MPC) and the horizon length. The laws are compared with each other and with PD, LQR and the tuned PID and LQR of this project on three routes of decreasing corridor half-width: M1 (10 mm, the L1 board), M2 (6 mm, the L2 board) and M3 (4 mm, a synthetic serpentine).

All of its results are from simulation and none were validated on the UR7e. Its controllers are also not the MPC of the Results section above: they are offline Python laws in [`maze_control/study/`](src/maze_control/maze_control/study/) (20-step horizon, 50 Hz), run by the experiment scripts in [`scripts/study/`](src/maze_control/scripts/study/) on a study plant with gain error, tilt bias and rolling loss, and in a minimal MuJoCo plant with walls and a 60 ms command delay.

![Ball paths of the baselines and the MPC laws on M1, M2 and M3, on the maze walls](docs/c231a/results/exp6_trajectories.png)

*Nominal study plant, one run per law on each route, on the maze walls: baselines on the left, MPC laws on the right. Blue is the corridor given to the MPC, the dotted line the route.*

No single design was best on every route; which one to use depends on the corridor width and on whether time or path accuracy matters more.

- Report (4 pages): [`docs/c231a/report/main.pdf`](docs/c231a/report/main.pdf)
- Results per experiment, with the data behind every number: [`docs/c231a/results/README.md`](docs/c231a/results/README.md)
- Presentation (5 min): [youtu.be/aYNHoYZDJFU](https://youtu.be/aYNHoYZDJFU)

## Quick start (simulation)

![The UR7e holding the L1 maze board at the start pose](docs/media/sim.png)

*The sim's start pose: the L1 maze, its four ArUco stickers and the ball in the start cell.*

You need [podman](https://podman.io) (or Docker) and [distrobox](https://distrobox.it); everything else is in one container. Build it once:

```bash
./docker/build.sh
```

```bash
distrobox assemble create --file docker/distrobox.ini
```

Then enter it, build the workspace and start the whole chain in the sim:

```bash
distrobox enter maze-sim
```

```bash
colcon build --symlink-install && source install/setup.bash
```

```bash
ros2 launch maze_bringup full_chain.launch.py controller:=mpc level:=L1
```

`controller` is `pid`, `lqr` or `mpc`; `level` is `L1` or `L2`; `viewer:=false` runs headless. Each run's numbers land in `runs/<time>_<label>/`. More on the container (GPU, DDS, rebuilding, the lab PC): [`docker/README.md`](docker/README.md). More launch options and batch runs: [`src/maze_bringup/README.md`](src/maze_bringup/README.md).

## On the robot

| Doc | For |
|---|---|
| [`RUN.md`](RUN.md) | One page for a lab session: home, perception + tilt control, ball runs |
| [`RUN_ARM.md`](RUN_ARM.md) | The arm, the gripper and `tilt_control` |
| [`RUN_PERCEPTION.md`](RUN_PERCEPTION.md) | Lab PC setup, the camera and the ball tracker |
| [`docs/real_robot_test_plan.md`](docs/real_robot_test_plan.md) | The test procedure, stage by stage, with pass numbers |
| [`docs/perception_lab.md`](docs/perception_lab.md) | Camera calibration and the perception checks |

## More documents

- Proposal: [`proposal/206A_Final_Project_Proposal.pdf`](proposal/206A_Final_Project_Proposal.pdf) (source: [`proposal/main.md`](proposal/main.md))
- Sim controller comparison, 50 runs per controller (2026-11-30): [`docs/c3_results.md`](docs/c3_results.md)
- Robot run data and analyses: [`docs/data/`](docs/data/), figures in [`docs/figures/`](docs/figures/)
- C231A MPC design study: [report](docs/c231a/report/main.pdf), [results](docs/c231a/results/README.md), [reading notes](docs/c231a/reading_notes.md)
- Design specs: [`docs/superpowers/specs/`](docs/superpowers/specs/)
- Work plan and task status: [GitHub Project board](https://github.com/users/leokim10073/projects/1)

## Team

| Name | Email |
|---|---|
| TienChun (Leo) Chen | leotcchen@berkeley.edu |
| Jing Xu | jing_xu1112@berkeley.edu |
| Chelsea Yan | chelseayan@berkeley.edu |
| Zhuoren Li | gabriel.li@berkeley.edu |
| Steven Wu | chiachien_wu@berkeley.edu |

## Branches and commits

Work happens on `feat/<area>` branches and merges into `main` through pull requests.

Start every commit title with the area in brackets, for example `[proposal] switch project to UR7e ball-in-maze` or `[sim] add ball friction`.
