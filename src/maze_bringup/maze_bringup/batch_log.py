"""One log format for every ball run, sim or robot (#8, #49), and the per-controller summary.

A run is one row of RUN_COLUMNS. Rows come from:
- run_report's summary.yaml (sim batches from batch_sim, or robot runs started by full_chain), or
- a hand-filled CSV with the same columns (the robot results sheet in docs/real_robot_test_plan.md;
  unknown cells empty).

    ros2 run maze_bringup batch_summary runs/batch_20261130 runs/robot_20261205 --out results/c3

writes <out>/runs.csv (every run), summary.csv and summary.md (one row per platform, level, controller
and config) and comparison.png. Plain Python (numpy, yaml, matplotlib); no ROS.

Wall hits: `wall_hits` counts contacts from /ball/state (perception; sim and robot, so the two
compare); `wall_hits_truth` counts them from the sim's true ball pose (sim only). Both start when the
ball's surface comes within 0.5 mm of a CAD wall.
"""

import argparse
import csv
import math
import os
from pathlib import Path
from typing import Dict, Iterable, List, Optional

import numpy as np
import yaml

RUN_COLUMNS = [
    "date", "platform", "level", "controller", "controller_config", "run", "label",
    "start_offset_x_mm", "start_offset_y_mm",
    "success", "end", "time_to_goal_s",
    "wall_hits_truth", "wall_hits", "min_wall_clearance_truth_mm", "min_wall_clearance_mm",
    "corridor_excursion_max_mm", "cross_track_mean_mm", "cross_track_max_mm",
    "max_tilt_cmd_deg", "max_tilt_state_deg", "replans",
    "tracking_ok_pct", "state_rate_hz", "state_gaps_over_0.2s", "latency_median_ms",
    "notes", "source",
]

SUMMARY_COLUMNS = [
    "platform", "level", "controller", "controller_config", "runs", "goals", "success_rate",
    "time_mean_s", "time_std_s", "time_median_s",
    "wall_hits_truth_mean", "wall_hits_truth_std", "wall_hits_mean", "wall_hits_std",
    "corridor_excursion_max_mm_mean", "max_tilt_cmd_deg_mean", "replans_mean",
]

GROUP = ("platform", "level", "controller", "controller_config")


def _num(v) -> float:
    """A cell as a float; empty, None, 'nan' and unparsable cells are NaN."""
    if v is None or isinstance(v, bool):
        return float(v) if isinstance(v, bool) else float("nan")
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


def _bool(v) -> bool:
    if isinstance(v, bool):
        return v
    return str(v).strip().lower() in ("true", "1", "y", "yes")


def row_from_summary(summary: Dict, source: str = "") -> Dict:
    """One RUN_COLUMNS row from a run_report summary.yaml dict."""
    row = {c: summary.get(c, "") for c in RUN_COLUMNS}
    off = summary.get("start_offset_mm") or ["", ""]
    row["start_offset_x_mm"], row["start_offset_y_mm"] = off[0], off[1]
    cfg = summary.get("controller_config") or ""
    row["controller_config"] = os.path.basename(cfg)
    row["source"] = source
    if not row["controller"]:  # old summaries: the label is <controller>_<level>[...]
        row["controller"] = str(summary.get("label", "")).split("_")[0]
    return {k: ("" if v is None else v) for k, v in row.items()}


def collect(paths: Iterable[str]) -> List[Dict]:
    """Rows from summary.yaml files (found recursively under directories) and run CSVs."""
    rows = []
    for p in map(Path, paths):
        if p.is_dir():
            for f in sorted(p.rglob("summary.yaml")):
                rows.append(row_from_summary(yaml.safe_load(f.read_text()) or {}, str(f.parent)))
        elif p.suffix == ".yaml":
            rows.append(row_from_summary(yaml.safe_load(p.read_text()) or {}, str(p.parent)))
        elif p.suffix == ".csv":
            with open(p, newline="") as f:
                for r in csv.DictReader(f):
                    rows.append({c: r.get(c, "") for c in RUN_COLUMNS} | {"source": r.get("source") or str(p)})
        else:
            raise ValueError(f"{p}: expected a directory, a summary.yaml or a runs CSV")
    return rows


def write_runs(rows: List[Dict], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=RUN_COLUMNS)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in RUN_COLUMNS})


def _stats(values: List[float]):
    v = np.asarray([x for x in values if not math.isnan(x)], float)
    if len(v) == 0:
        return float("nan"), float("nan"), float("nan")
    return float(v.mean()), float(v.std(ddof=1)) if len(v) > 1 else 0.0, float(np.median(v))


def summarize(rows: List[Dict]) -> List[Dict]:
    """One row per (platform, level, controller, config). Time over successful runs only; wall hits,
    excursion, tilt and replans over all runs."""
    groups: Dict[tuple, List[Dict]] = {}
    for r in rows:
        groups.setdefault(tuple(r.get(k, "") for k in GROUP), []).append(r)
    out = []
    for key in sorted(groups, key=lambda k: (k[0] != "sim", k[1], _controller_order(k[2]), k[3])):
        rs = groups[key]
        ok = [_bool(r["success"]) for r in rs]
        times = [_num(r["time_to_goal_s"]) for r, s in zip(rs, ok) if s]
        t_mean, t_std, t_med = _stats(times)
        wt_mean, wt_std, _ = _stats([_num(r["wall_hits_truth"]) for r in rs])
        w_mean, w_std, _ = _stats([_num(r["wall_hits"]) for r in rs])
        out.append(dict(zip(GROUP, key)) | {
            "runs": len(rs), "goals": sum(ok), "success_rate": sum(ok) / len(rs),
            "time_mean_s": t_mean, "time_std_s": t_std, "time_median_s": t_med,
            "wall_hits_truth_mean": wt_mean, "wall_hits_truth_std": wt_std,
            "wall_hits_mean": w_mean, "wall_hits_std": w_std,
            "corridor_excursion_max_mm_mean": _stats([_num(r["corridor_excursion_max_mm"]) for r in rs])[0],
            "max_tilt_cmd_deg_mean": _stats([_num(r["max_tilt_cmd_deg"]) for r in rs])[0],
            "replans_mean": _stats([_num(r["replans"]) for r in rs])[0],
        })
    return out


def _controller_order(name: str) -> tuple:
    order = {"pid": 0, "lqr": 1, "mpc": 2}
    return (order.get(name, 9), name)


def _fmt(v, nd=2) -> str:
    if isinstance(v, float):
        return "–" if math.isnan(v) else f"{v:.{nd}f}"
    return str(v)


def write_summary(summary: List[Dict], csv_path: Path, md_path: Optional[Path] = None) -> str:
    """Write summary.csv; return (and write, if md_path) the Markdown table."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_COLUMNS)
        w.writeheader()
        for s in summary:
            w.writerow({k: (round(v, 4) if isinstance(v, float) and not math.isnan(v) else v)
                        for k, v in s.items()})
    lines = [
        "| Platform | Level | Controller | Config | Goal / runs | Time mean ± std (s) | Time median (s) "
        "| Wall hits / run, sim truth | Wall hits / run, perception | Max corridor excursion (mm) "
        "| Max tilt cmd (°) | Replans / run |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for s in summary:
        truth = "–" if math.isnan(s["wall_hits_truth_mean"]) else \
            f"{s['wall_hits_truth_mean']:.1f} ± {s['wall_hits_truth_std']:.1f}"
        lines.append(
            f"| {s['platform']} | {s['level']} | {s['controller']} | {s['controller_config']} "
            f"| {s['goals']} / {s['runs']} ({100 * s['success_rate']:.0f}%) "
            f"| {_fmt(s['time_mean_s'])} ± {_fmt(s['time_std_s'])} | {_fmt(s['time_median_s'])} "
            f"| {truth} | {_fmt(s['wall_hits_mean'], 1)} ± {_fmt(s['wall_hits_std'], 1)} "
            f"| {_fmt(s['corridor_excursion_max_mm_mean'], 1)} | {_fmt(s['max_tilt_cmd_deg_mean'], 1)} "
            f"| {_fmt(s['replans_mean'], 1)} |")
    md = "\n".join(lines) + "\n"
    if md_path is not None:
        md_path.write_text(md)
    return md


# light-mode categorical slots 1-2 of the dataviz reference palette: sim, robot
PLATFORM_COLORS = {"sim": "#2a78d6", "robot": "#eb6834"}
INK, INK_2, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def plot(rows: List[Dict], summary: List[Dict], path: Path) -> None:
    """Three panels per controller (x) and platform (color): completion rate, time to goal of each
    successful run with mean ± std, wall hits per run (sim truth where there is one, else perception)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    groups = [(s["platform"], s["level"], s["controller"], s["controller_config"]) for s in summary]
    labels = [f"{c}\n{cfg}" if p == "sim" else f"{c}\n{cfg} (robot)" for p, _l, c, cfg in groups]
    x = np.arange(len(groups))
    fig, axes = plt.subplots(1, 3, figsize=(max(9.0, 3.2 * len(groups) + 3), 3.8))
    for ax in axes:
        ax.set_facecolor("#fcfcfb")
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(INK_2)
        ax.tick_params(colors=INK_2, labelsize=8)
        ax.set_xticks(x, labels)
    rng = np.random.default_rng(0)

    def runs_of(g):
        return [r for r in rows if tuple(r.get(k, "") for k in GROUP) == g]

    ax = axes[0]
    for i, (g, s) in enumerate(zip(groups, summary)):
        ax.bar(i, 100 * s["success_rate"], width=0.55, color=PLATFORM_COLORS.get(g[0], INK_2))
        ax.text(i, 100 * s["success_rate"] + 2, f"{s['goals']}/{s['runs']}", ha="center", va="bottom",
                color=INK, fontsize=9)
    ax.set_ylim(0, 112)
    ax.set_title("Completion rate (%)", color=INK, fontsize=10, loc="left")

    ax = axes[1]
    for i, (g, s) in enumerate(zip(groups, summary)):
        t = [_num(r["time_to_goal_s"]) for r in runs_of(g) if _bool(r["success"])]
        if t:
            ax.scatter(i + rng.uniform(-0.15, 0.15, len(t)), t, s=14, color=PLATFORM_COLORS.get(g[0], INK_2),
                       alpha=0.55, linewidths=0)
            ax.errorbar(i + 0.3, s["time_mean_s"], yerr=s["time_std_s"], fmt="o", ms=6, color=INK,
                        capsize=4, lw=1.5)
            ax.text(i + 0.38, s["time_mean_s"], f"{s['time_mean_s']:.1f}", va="center", color=INK, fontsize=8)
    ax.set_xlim(-0.6, len(groups) - 0.2)
    ax.set_title("Time to goal, successful runs (s)", color=INK, fontsize=10, loc="left")

    ax = axes[2]
    for i, (g, s) in enumerate(zip(groups, summary)):
        truth = not math.isnan(s["wall_hits_truth_mean"])
        key = "wall_hits_truth" if truth else "wall_hits"
        h = [_num(r[key]) for r in runs_of(g)]
        h = [v for v in h if not math.isnan(v)]
        if h:
            ax.scatter(i + rng.uniform(-0.15, 0.15, len(h)), h, s=14, color=PLATFORM_COLORS.get(g[0], INK_2),
                       alpha=0.55, linewidths=0)
            m = float(np.mean(h))
            ax.errorbar(i + 0.3, m, yerr=float(np.std(h, ddof=1)) if len(h) > 1 else 0.0, fmt="o", ms=6,
                        color=INK, capsize=4, lw=1.5)
            ax.text(i + 0.38, m, f"{m:.1f}", va="center", color=INK, fontsize=8)
    ax.set_xlim(-0.6, len(groups) - 0.2)
    ax.set_ylim(bottom=0)
    ax.set_title("Wall hits per run (sim: true pose)", color=INK, fontsize=10, loc="left")

    platforms = sorted({g[0] for g in groups}, key=lambda p: p != "sim")
    if len(platforms) > 1:
        from matplotlib.patches import Patch
        fig.legend(handles=[Patch(color=PLATFORM_COLORS.get(p, INK_2), label=p) for p in platforms],
                   loc="upper right", frameon=False, fontsize=9)
    levels = sorted({g[1] for g in groups})
    fig.suptitle(f"Controller comparison, {', '.join(levels)} (dots: runs; black: mean ± std)",
                 color=INK, fontsize=11, x=0.01, ha="left")
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("inputs", nargs="+", help="run folders (searched for summary.yaml), summary.yaml or runs CSVs")
    ap.add_argument("--out", default="results/c3", help="output folder")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args(argv)
    rows = collect(a.inputs)
    if not rows:
        raise SystemExit("no runs found")
    out = Path(a.out)
    write_runs(rows, out / "runs.csv")
    summary = summarize(rows)
    md = write_summary(summary, out / "summary.csv", out / "summary.md")
    if not a.no_plot:
        plot(rows, summary, out / "comparison.png")
    print(md)
    print(f"{len(rows)} runs -> {out}/")


if __name__ == "__main__":
    main()
