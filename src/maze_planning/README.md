# Route planner (`maze_planning`)

Part of the [UR7e ball-in-maze](../../README.md) project. Commands run from the repo root unless they `cd`.

`maze_planning` plans the ball's route from its current position to the goal: a grid path that keeps the ball's clearance from walls and holes, shortened where a straight line is free, with a safe corridor per route point, and a new plan when the ball leaves its corridors. It is C++. The contract is [contract 3 in `docs/interfaces.md`](../../docs/interfaces.md).

| Topic | Type | Notes |
|---|---|---|
| `/maze/map` (in) | `maze_interfaces/MazeMap` | Walls, holes, start and goal from [`maze_cad_map`](../maze_cad_map/README.md) (contract 1) |
| `/ball/state` (in) | `maze_interfaces/BallState` | The route starts at the ball; also used to decide when to replan (contract 2) |
| `/maze/route` (out) | `maze_interfaces/PlannedRoute` | Path, corridors, `plan_id`, status; read by `mpc_node` |
| `/maze/path` (out) | `nav_msgs/Path` | The same path alone; read by `pid_node` and `lqr_node`, and drawn by RViz |

## Run (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch maze_planning planner.launch.py          # use_sim_time:=false on the robot
```

It needs `/maze/map` and `/ball/state`, so start the sim, perception and the CAD map first, or use the [full chain launch](../maze_bringup/README.md), which starts everything in order.

[`config/planner.yaml`](config/planner.yaml) holds every parameter, and every key is required: the ball radius, the wall and hole margins, the preferred wall clearance and its cost, the route point spacing, and the replan rules (how far and for how many frames the ball must be outside its corridors, and the shortest time between plans).

## Tests (inside `maze-sim`)

```bash
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select maze_planning && colcon test-result --verbose
```

The gtests cover the blocked-cell grid, clearance, the grid planner, shortcuts, corridors, the route message, the replan monitor, the node, and full plans on L1 and L2.
