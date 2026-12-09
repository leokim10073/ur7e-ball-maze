"""N MuJoCo runs per controller on one level, for the controller comparison (#8, #49).

Run from the repo root, in the maze-sim container, with a ROS_DOMAIN_ID of your own:

    ros2 run maze_bringup batch_sim --controllers pid lqr mpc --runs 20 --out runs/batch_L1
    ros2 run maze_bringup batch_sim --controllers mpc --runs 5 --mpc-pythonpath /path/to/casadi/site-packages

What it does:
1. Starts the chain once without a ball controller (full_chain.launch.py controller:=none report:=false
   viewer:=false): the sim, perception, the CAD map and tilt_control.
2. For run i = 0..N-1 and, inside it, each controller (so every controller gets the same N starts):
   sets sim_tools' ball_start_offset to a random offset (uniform in a disc of --jitter-mm, from
   --seed and i), calls /sim/reset, waits for the arm and the ball to settle, then starts run_report
   (platform sim), the planner and the controller. From the reset until the controller publishes,
   this runner sends a level /board/tilt_cmd: in the sim the velocity controller does not hold the
   arm, and without commands the board sags ~0.5 deg in a few seconds and rolls the ball off its
   start into a wall before the run begins. The run ends at the goal or after --timeout s of
   sim time; the planner and the controller are then stopped, so the next run starts from a fresh
   plan and fresh controller state.
3. Writes the per-run folders (run_report: summary.yaml, states.csv, truth.csv), batch.yaml (the
   arguments, the git commit and each controller's config) and the batch_summary output
   (runs.csv, summary.csv, summary.md, comparison.png) under --out.

A run whose chain never planned (no summary.yaml from run_report) still gets a row, as a failure
with end `no_run`, so the completion rate counts it.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml

from . import batch_log

CONTROLLERS = ("pid", "lqr", "mpc")
SETTLE_S = 1.5  # sim s after a reset: the arm back at home, the ball at rest, tilt_control resynced
TILT_CMD = "/board/tilt_cmd"
LEVEL_PERIOD_S = 0.02


def start_offsets(n: int, jitter_mm: float, seed: int) -> List[Tuple[float, float]]:
    """n start offsets (dx, dy) in mm, uniform in a disc of radius jitter_mm; run 0 is the nominal start."""
    rng = np.random.default_rng(seed)
    out = [(0.0, 0.0)]
    while len(out) < n:
        r = jitter_mm * math.sqrt(rng.uniform())
        a = rng.uniform(0.0, 2.0 * math.pi)
        out.append((round(r * math.cos(a), 3), round(r * math.sin(a), 3)))
    return out[:n]


def controller_config(controller: str, overrides: Dict[str, str]) -> str:
    """The config file a controller runs with in the sim: <controller>.yaml as full_chain picks it,
    unless --config overrides it."""
    if controller in overrides:
        return str(Path(overrides[controller]).resolve())
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("maze_control"), "config", f"{controller}.yaml")


def level_config(controller: str, level: str, overrides: Dict[str, str]) -> str:
    """The level's own values that go on top of <controller>.yaml, <controller>.<level>.yaml, as
    full_chain picks them; '' when the level has none or --config overrides the controller's file."""
    if controller in overrides:
        return ""
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory("maze_control"), "config", f"{controller}.{level}.yaml")
    return path if os.path.isfile(path) else ""


def no_run_summary(controller, cfg, level, run, offset, label, why) -> Dict:
    """summary.yaml for a run that run_report never started (the chain did not plan)."""
    return {"success": False, "time_to_goal_s": None, "end": why, "label": label, "level": level,
            "platform": "sim", "controller": controller, "controller_config": cfg, "run": run,
            "start_offset_mm": list(offset), "date": time.strftime("%Y-%m-%d %H:%M:%S")}


def parse_overrides(items: List[str]) -> Dict[str, str]:
    out = {}
    for it in items or []:
        if "=" not in it:
            raise SystemExit(f"--config {it}: expected <controller>=<file>")
        k, v = it.split("=", 1)
        out[k] = v
    return out


def git_commit(repo: Path) -> str:
    try:
        sha = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], capture_output=True,
                             text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(repo), "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True).stdout.strip()
        return sha + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


class Procs:
    """Child launches, each in its own process group so Ctrl-C reaches every node it started."""

    def __init__(self):
        self.procs: List[subprocess.Popen] = []

    def start(self, cmd, log: Path, env=None) -> subprocess.Popen:
        p = subprocess.Popen(cmd, stdout=open(log, "w"), stderr=subprocess.STDOUT, env=env,
                             start_new_session=True)
        self.procs.append(p)
        return p

    @staticmethod
    def stop(p: subprocess.Popen, timeout=15.0) -> None:
        if p.poll() is not None:
            return
        try:
            os.killpg(p.pid, signal.SIGINT)
            p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait(timeout=5)
        except ProcessLookupError:
            pass

    def stop_all(self) -> None:
        for p in reversed(self.procs):
            self.stop(p)


class Sim:
    """The ROS side: /sim/reset, sim_tools' ball_start_offset, the controller states, the sim clock."""

    def __init__(self):
        import rclpy
        from controller_manager_msgs.srv import ListControllers
        from rcl_interfaces.srv import SetParameters
        from rclpy.parameter import Parameter
        from maze_interfaces.msg import BoardTilt
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_srvs.srv import Trigger

        self.rclpy, self.Parameter = rclpy, Parameter
        self.ListControllers, self.SetParameters, self.Trigger = ListControllers, SetParameters, Trigger
        rclpy.init()
        self.node = rclpy.create_node("batch_sim", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.reset_cli = self.node.create_client(Trigger, "/sim/reset")
        self.param_cli = self.node.create_client(SetParameters, "/sim_tools/set_parameters")
        self.list_cli = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.BoardTilt = BoardTilt
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.level_pub = self.node.create_publisher(BoardTilt, TILT_CMD, qos)
        self.holding = False
        self.node.create_timer(LEVEL_PERIOD_S, self._level_tick)

    def hold_level(self, on: bool) -> None:
        """Send a level tilt_cmd at 50 Hz (on) or stop (off)."""
        self.holding = on

    def _level_tick(self):
        if not self.holding:
            return
        if self.node.count_publishers(TILT_CMD) > 1:  # the ball controller is up: hand over to it
            self.holding = False
            return
        msg = self.BoardTilt()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "maze_board"
        self.level_pub.publish(msg)

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"{client.srv_name} not available")
        future = client.call_async(request)
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"{client.srv_name} did not answer within {timeout} s")
        return future.result()

    def spin_until(self, pred, timeout) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return pred()

    def wait_sim_s(self, seconds, timeout=60.0) -> bool:
        self.spin_until(lambda: self.now() > 0.0, timeout)
        t0 = self.now()
        return self.spin_until(lambda: self.now() - t0 >= seconds, timeout)

    def velocity_active(self) -> bool:
        try:
            res = self.call(self.list_cli, self.ListControllers.Request(), timeout=5.0)
        except RuntimeError:
            return False
        return any(c.name == "forward_velocity_controller" and c.state == "active" for c in res.controller)

    def wait_ready(self, timeout) -> bool:
        """The chain is up: /sim/reset exists and tilt_control has the velocity controller active."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.reset_cli.service_is_ready() and self.velocity_active():
                return True
            self.spin_until(lambda: False, 1.0)
        return False

    def reset(self, offset_mm: Tuple[float, float]) -> None:
        req = self.SetParameters.Request()
        req.parameters = [self.Parameter("ball_start_offset",
                                         value=[offset_mm[0] / 1000.0, offset_mm[1] / 1000.0]).to_parameter_msg()]
        res = self.call(self.param_cli, req)
        if not all(r.successful for r in res.results):
            raise RuntimeError(f"setting ball_start_offset failed: {[r.reason for r in res.results]}")
        self.hold_level(True)
        res = self.call(self.reset_cli, self.Trigger.Request(), timeout=60.0)
        if not res.success:
            raise RuntimeError(f"/sim/reset failed: {res.message}")
        if not self.spin_until(self.velocity_active, 20.0):
            raise RuntimeError("forward_velocity_controller not active after the reset")
        self.wait_sim_s(SETTLE_S)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def run_one(sim: Sim, procs: Procs, a, controller: str, cfg: str, level_cfg: str, run: int, offset,
            out: Path) -> Path:
    """One run; returns the run's folder (written by run_report, or here for a run that never started).
    `level_cfg`: the level's own values on top of `cfg` (level_config), '' for none."""
    label = f"{controller}_{a.level}_{run:03d}"
    run_dir = out / controller
    run_dir.mkdir(parents=True, exist_ok=True)
    logs = out / "logs"
    logs.mkdir(exist_ok=True)
    before = set(run_dir.iterdir())
    sim.reset(offset)

    report = procs.start([
        "ros2", "run", "maze_bringup", "run_report", "--ros-args",
        "-p", "use_sim_time:=true", "-p", f"label:={label}", "-p", f"out_dir:={run_dir}",
        "-p", f"timeout:={a.timeout}", "-p", f"level:={a.level}", "-p", f"ball_radius:={a.ball_radius}",
        "-p", f"cad_scripts:={a.repo / 'maze_CAD' / 'scripts'}",
        "-p", "platform:=sim", "-p", f"controller:={controller}", "-p", f"controller_config:={level_cfg or cfg}",
        "-p", f"run:={run}", "-p", f"start_offset_mm:=[{offset[0]}, {offset[1]}]",
    ], logs / f"{label}_report.log")
    sim.spin_until(lambda: False, a.report_lead)  # run_report subscribed before the first route; level hold on

    env = dict(os.environ)
    if controller == "mpc" and a.mpc_pythonpath:
        env["PYTHONPATH"] = a.mpc_pythonpath + os.pathsep + env.get("PYTHONPATH", "")
    planner = procs.start(["ros2", "launch", "maze_planning", "planner.launch.py", "use_sim_time:=true"],
                          logs / f"{label}_planner.log")
    ctrl = procs.start(["ros2", "launch", "maze_control", f"{controller}.launch.py", "use_sim_time:=true",
                        f"config:={cfg}", *([f"level:={a.level}"] if level_cfg else [])],
                       logs / f"{label}_controller.log", env=env)
    try:
        # spin while waiting: the level hold runs until the controller publishes
        sim.spin_until(lambda: report.poll() is not None, a.wall_timeout)
    finally:
        sim.hold_level(False)
        Procs.stop(ctrl)
        Procs.stop(planner)
        Procs.stop(report)

    new = sorted(set(run_dir.iterdir()) - before)
    new = [d for d in new if (d / "summary.yaml").exists()]
    if new:
        return new[-1]
    d = run_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_{label}"
    d.mkdir(parents=True, exist_ok=True)
    (d / "summary.yaml").write_text(yaml.safe_dump(
        no_run_summary(controller, level_cfg or cfg, a.level, run, offset, label, "no_run"), sort_keys=False))
    return d


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--controllers", nargs="+", default=list(CONTROLLERS), choices=CONTROLLERS)
    ap.add_argument("--runs", type=int, default=20, help="runs per controller")
    ap.add_argument("--level", default="L1")
    ap.add_argument("--jitter-mm", type=float, default=3.0, help="start offset radius, mm (run 0: none)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=60.0, help="sim s per run before it counts as failed")
    ap.add_argument("--out", default=f"runs/batch_{time.strftime('%Y%m%d_%H%M%S')}")
    ap.add_argument("--repo", default=os.getcwd(), help="repo root (maze_CAD/scripts for the CAD walls)")
    ap.add_argument("--ball-radius", type=float, default=0.0125)
    ap.add_argument("--sim-config", default="", help="sim.yaml for the whole batch (e.g. other friction)")
    ap.add_argument("--config", action="append", metavar="CTRL=FILE",
                    help="controller config override, e.g. lqr=src/maze_control/config/lqr.yaml")
    ap.add_argument("--mpc-pythonpath", default=os.environ.get("MPC_PYTHONPATH", ""),
                    help="prepended to PYTHONPATH for the MPC only (casadi)")
    ap.add_argument("--viewer", action="store_true", help="open the MuJoCo viewer")
    ap.add_argument("--report-lead", type=float, default=2.0, help="wall s between run_report and the planner")
    ap.add_argument("--startup-timeout", type=float, default=180.0, help="wall s for the chain to come up")
    a = ap.parse_args(argv)
    a.repo = Path(a.repo).resolve()
    a.wall_timeout = 4.0 * a.timeout + 60.0  # sim time can run well below real time with the camera on

    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(exist_ok=True)
    overrides = parse_overrides(a.config)
    configs = {c: controller_config(c, overrides) for c in a.controllers}
    level_configs = {c: level_config(c, a.level, overrides) for c in a.controllers}
    offsets = start_offsets(a.runs, a.jitter_mm, a.seed)
    (out / "batch.yaml").write_text(yaml.safe_dump({
        "date": time.strftime("%Y-%m-%d %H:%M:%S"), "commit": git_commit(a.repo), "level": a.level,
        "runs": a.runs, "seed": a.seed, "jitter_mm": a.jitter_mm, "timeout_s": a.timeout,
        "sim_config": a.sim_config or "maze_sim_description/config/sim.yaml",
        "controllers": {c: os.path.basename(level_configs[c] or p) for c, p in configs.items()},
        "controller_config_paths": configs, "controller_level_config_paths": level_configs, "start_offsets_mm": [list(o) for o in offsets],
    }, sort_keys=False))

    procs = Procs()
    sim: Optional[Sim] = None
    try:
        base = ["ros2", "launch", "maze_bringup", "full_chain.launch.py", "controller:=none", "report:=false",
                f"level:={a.level}", f"ball_radius:={a.ball_radius}", f"viewer:={str(a.viewer).lower()}"]
        if a.sim_config:
            base.append(f"sim_config:={Path(a.sim_config).resolve()}")
        procs.start(base, out / "logs" / "chain.log")
        sim = Sim()
        print(f"waiting for the sim and tilt_control (log: {out / 'logs' / 'chain.log'})", flush=True)
        if not sim.wait_ready(a.startup_timeout):
            raise SystemExit("the chain did not come up: see logs/chain.log")
        for run, offset in enumerate(offsets):
            for c in a.controllers:
                t0 = time.monotonic()
                d = run_one(sim, procs, a, c, configs[c], level_configs[c], run, offset, out)
                s = yaml.safe_load((d / "summary.yaml").read_text()) or {}
                t = s.get("time_to_goal_s")
                print(f"[{run + 1}/{a.runs}] {c:3s} offset ({offset[0]:+.1f}, {offset[1]:+.1f}) mm: "
                      f"{s.get('end')} {'' if t is None else f'{t:.2f} s'} "
                      f"wall hits {s.get('wall_hits_truth')} (truth) {s.get('wall_hits')} (perception), "
                      f"replans {s.get('replans')}  [{time.monotonic() - t0:.0f} s wall]", flush=True)
    except KeyboardInterrupt:
        print("interrupted: summarizing the runs so far", flush=True)
    finally:
        procs.stop_all()
        if sim is not None:
            sim.close()

    rows = batch_log.collect([str(out / c) for c in a.controllers if (out / c).exists()])
    if rows:
        batch_log.write_runs(rows, out / "runs.csv")
        summary = batch_log.summarize(rows)
        print(batch_log.write_summary(summary, out / "summary.csv", out / "summary.md"))
        batch_log.plot(rows, summary, out / "comparison.png")
        print(f"{len(rows)} runs -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
