"""Part 3 of the controller comparison: every change to each controller from 2026-12-06 to 2026-12-09, and the
runs before and after it.

    PYTHONPATH=src/maze_bringup:src/maze_control python3 compare_history.py skeleton <repo> <changes.csv>
    ... check <repo> <changes.csv> <params.yaml>
    ... before_after <repo> <changes.csv> <out.csv>
    ... counts <changes.csv> <params.yaml>

skeleton adds a row for every commit in range that is not in the CSV yet (class, kept, failed_without, runs and
note empty) and never changes a row that is there. check lists what is missing or wrong (exit 1). before_after
computes the Part 1 numbers (s5_compare.run_row) of the runs named in runs_before / runs_after, per level.

Classes: model (a measured value corrected), general (works anywhere on any maze), case (added for one place or
one situation, with a threshold tuned to it), shared (outside the controllers; counted for no controller).
One rule for all three: a mechanism that works on any stall or anywhere on any maze is general, even if one spot
motivated it; a threshold or value whose recorded reason names a place or one observed situation is case; a
change that holds both is split into two rows. An uncommitted edit with no reason recorded is general.
kept: main (in main's config or code, or in effect for the 12-09 record runs) or dropped.
"""
import csv
import os
import re
import subprocess
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import s5_figstyle as fs  # noqa: E402
import s5_compare as sc  # noqa: E402

COLUMNS = ["date", "controller", "sha", "subject", "class", "kept", "failed_without", "runs_before", "runs_after", "note"]
CTRLS = ("pid", "lqr", "mpc")
CLASSES = ("model", "general", "case", "shared")
COUNTED = ("model", "general", "case")
KEPT = ("main", "dropped")
KINDS = ("physical", "cost", "limit", "threshold", "plumbing")
CONFIG = "src/maze_control/config"
CODE = "src/maze_control/maze_control"
PATHS = ["%s/%s.yaml" % (CONFIG, c) for c in CTRLS] + ["%s/%s" % (CODE, c) for c in CTRLS + ("common",)]
SAME = "same change as "   # a row whose note starts with this is listed but not counted
ENDS = ("goal", "timeout", "ctrl-c")
# Run sets that ran with a max_tilt edited in the working tree, not the one at their commit (README 2026-12-09).
WORKTREE_MAX_TILT = {"mpc_stall_tilt08": 0.08}
# Run sets that ran with controller edits in the working tree, by hand from the READMEs and commit text:
# (sha of the same change if it was committed later, else "", text).
WORKTREE_EDITS = {
    "mpc_stall_tilt08": [("89f5c36", "max_tilt 0.08 working-tree edit")],          # README 12-09
    "lqr_qint": [("71eecb8", "lqr.yaml integral working-tree edit")],             # README 12-08
    "pid_slow": [("", "max_rate 0.2 working-tree edit (by hand, 10fcf44 message)")],
}
# Runs whose summary.yaml has no commit in notes: the commit from the README.
RUN_COMMIT = {"20261207_000120_robot_pid_L1_s51": "15d173e"}   # README 12-07: "main 15d173e"
CAMERA_HZ = 10.0   # sides whose median ball-state rates differ by more than this: "camera rate changed too"
HISTORY_SINCE = "2026-12-01 00:00:00"   # how far back a run's commit history is searched for changes
BA_COLUMNS = ["change", "controller", "subject", "class", "level", "side", "day", "board", "n_runs", "runs", "commits",
              "state_rate_hz", "outcomes", "time_to_goal", "held_max_s", "held_max_at", "held_total_s", "xt_mean",
              "xt_max", "tilt_limit_share", "note"]


def _git(repo, *args, ok=False):
    p = subprocess.run(["git", "-C", repo] + list(args), capture_output=True, text=True)
    if p.returncode != 0 and not ok:
        raise RuntimeError("git %s: %s" % (" ".join(args), p.stderr.strip()))
    return p.stdout if p.returncode == 0 else None


def _controllers(files):
    if any(f.startswith(CODE + "/common/") for f in files):
        return list(CTRLS)
    return [c for c in CTRLS if any(f == "%s/%s.yaml" % (CONFIG, c) or f.startswith("%s/%s/" % (CODE, c)) for f in files)]


def commits(repo, since="2026-12-06", until="2026-12-10"):
    """Commits on any ref (no merges) from `since` 00:00 to `until` 00:00 (commit time) that touch a controller's
    config or code, oldest first: date (author, YYYY-MM-DD), sha, subject, controllers (a common/ change counts for
    all three), on_main, branches."""
    log = _git(repo, "log", "--all", "--no-merges", "--since=%s 00:00:00" % since, "--until=%s 00:00:00" % until,
               "--format=%H%x09%ad%x09%s", "--date=short", "--", *PATHS)
    out = []
    for line in reversed(log.splitlines()):
        sha, date, subject = line.split("\t", 2)
        files = _git(repo, "show", "--name-only", "--format=", sha, "--", *PATHS).split()
        on_main = subprocess.run(["git", "-C", repo, "merge-base", "--is-ancestor", sha, "main"],
                                 capture_output=True).returncode == 0
        branches = sorted(set(_git(repo, "branch", "-a", "--contains", sha, "--format=%(refname:short)").split()))
        out.append(dict(date=date, sha=sha, subject=subject, controllers=_controllers(files), on_main=on_main,
                        branches=branches))
    return out


def read_rows(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return [{k: (r.get(k) or "") for k in COLUMNS} for r in csv.DictReader(f)]


def write_rows(path, rows, columns=COLUMNS):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns, lineterminator="\n")
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in columns})


def _match(row, sha):
    """The row's sha (at least 7 characters) is a prefix of sha."""
    return len(row["sha"]) >= 7 and sha.startswith(row["sha"])


def skeleton(repo, path):
    """Add a row per commit and controller that is not in the CSV; filled rows are kept as they are. Returns the
    number of rows added."""
    rows = read_rows(path); added = 0
    for c in commits(repo):
        for ctrl in c["controllers"]:
            if not any(_match(r, c["sha"]) and r["controller"] == ctrl for r in rows):
                rows.append(dict(date=c["date"], controller=ctrl, sha=c["sha"][:7], subject=c["subject"])); added += 1
    write_rows(path, rows)
    return added


def numeric_params(repo, ctrl):
    """Dotted names (under ros__parameters) of the numeric values of <ctrl>.yaml; booleans are not numbers here."""
    with open(os.path.join(repo, CONFIG, ctrl + ".yaml")) as f:
        p = yaml.safe_load(f)["maze_%s_controller" % ctrl]["ros__parameters"]
    out = []

    def walk(d, pre):
        for k, v in d.items():
            if isinstance(v, dict):
                walk(v, pre + k + ".")
            elif isinstance(v, (int, float)) and not isinstance(v, bool):
                out.append(pre + k)
    walk(p, "")
    return out


def check(repo, path, params_path):
    """Problems as a list of lines; [] if none."""
    rows = read_rows(path); errs = []
    for c in commits(repo):
        short = c["sha"][:7]
        if not any(_match(r, c["sha"]) for r in rows):
            errs.append("missing commit %s" % short); continue
        for ctrl in c["controllers"]:
            if not any(_match(r, c["sha"]) and r["controller"] == ctrl for r in rows):
                errs.append("missing commit %s for %s" % (short, ctrl))
    for r in rows:
        label = r["sha"] or r["subject"]
        if r["class"] not in CLASSES:
            errs.append("%s: class '%s' is not %s" % (label, r["class"], "/".join(CLASSES)))
        if r["kept"] not in KEPT:
            errs.append("%s: kept '%s' is not %s" % (label, r["kept"], "/".join(KEPT)))
        if r["class"] == "case" and not r["note"].strip():
            errs.append("%s: case row without a note (quote the reason)" % label)
    with open(params_path) as f:
        params = yaml.safe_load(f) or {}
    for ctrl in CTRLS:
        have = numeric_params(repo, ctrl); kinds = params.get(ctrl) or {}; listed = []
        for kind, names in kinds.items():
            if kind not in KINDS:
                errs.append("%s: kind '%s' is not %s" % (ctrl, kind, "/".join(KINDS)))
            listed += list(names or [])
        for k in have:
            if k not in listed:
                errs.append("%s: %s not in part3_params.yaml" % (ctrl, k))
        for k in sorted(set(listed)):
            if listed.count(k) > 1:
                errs.append("%s: %s listed under more than one kind" % (ctrl, k))
            if k not in have:
                errs.append("%s: %s is in part3_params.yaml but not in %s.yaml" % (ctrl, k, ctrl))
    return errs


def class_counts(rows):
    """{ctrl: {class: {'main': n, 'dropped': n}}} over model / general / case; shared rows and rows whose note
    starts with 'same change as' are not counted."""
    out = {c: {k: {"main": 0, "dropped": 0} for k in COUNTED} for c in CTRLS}
    for r in rows:
        if r["class"] in COUNTED and r["controller"] in CTRLS and not r["note"].startswith(SAME):
            out[r["controller"]][r["class"]][r["kept"]] += 1
    return out


def param_counts(params):
    """{ctrl: {kind: n}} from part3_params.yaml (already loaded)."""
    return {c: {k: len((params.get(c) or {}).get(k) or []) for k in KINDS} for c in CTRLS}


# ---- before / after

def board_of(name, level=None):
    """(day, board) of a run folder named <YYYYMMDD>_<HHMMSS>_... The board labels describe the L2 board, with the
    times of its adjustments from the READMEs: 12-08 ~16:33 (fix at the right-wall trap), 12-09 ~06:50 (second
    adjustment); the record set from 17:00 on 12-09. A day the READMEs do not place gets the day only. Every L1 run
    gets 'L1 board': README 12-09 says the L1 board is the one of 12-07, and no README records an L1 adjustment.
    level: from summary.yaml; None = read _L<n>_ from the name."""
    base = os.path.basename(name.rstrip("/"))
    m = re.match(r"(\d{4})(\d{2})(\d{2})_(\d{6})", base)
    day = "%s-%s-%s" % m.group(1, 2, 3); md = "%s-%s" % m.group(2, 3); hms = m.group(4)
    if level is None:
        lv = re.search(r"_(L\d)_", base); level = lv.group(1) if lv else None
    if level == "L1":
        return day, "L1 board"
    if md == "12-07":
        return day, "12-07"
    if md == "12-08":
        return day, "12-08 before fix" if hms < "163300" else "12-08 after fix"
    if md == "12-09":
        return day, "12-09 first" if hms < "065000" else ("12-09 second" if hms < "170000" else "12-09 record")
    return day, day


def max_tilt_of(repo, run_dir, ctrl, notes):
    """max_tilt in effect for a run: a known working-tree edit, else the config at the commit in notes
    (branch@sha), else today's config."""
    run_set = os.path.basename(os.path.dirname(os.path.abspath(run_dir)))
    if run_set in WORKTREE_MAX_TILT:
        return WORKTREE_MAX_TILT[run_set]
    m = re.search(r"@([0-9a-f]{7,40})", notes or "")
    text = _git(repo, "show", "%s:%s/%s.yaml" % (m.group(1), CONFIG, ctrl), ok=True) if m else None
    if text:
        try:
            return float(yaml.safe_load(text)["maze_%s_controller" % ctrl]["ros__parameters"]["limits"]["max_tilt"])
        except (KeyError, TypeError, ValueError):
            pass
    return sc.SETTINGS[ctrl]["max_tilt"]


def run_commit(repo, run_dir, summ):
    """Full sha of the code a run ran: notes (branch@sha) or RUN_COMMIT; None if unknown or not in this clone."""
    m = re.search(r"@([0-9a-f]{7,40})", summ.get("notes") or "")
    sha = m.group(1) if m else RUN_COMMIT.get(os.path.basename(os.path.abspath(run_dir)))
    if not sha:
        return None
    full = _git(repo, "rev-parse", "--verify", "-q", sha + "^{commit}", ok=True)
    return full.strip() if full else None


_PATCH, _HIST = {}, {}


def _patch_id(repo, sha):
    """patch-id of a commit's diff under src/maze_control (rebased copies of a change share it)."""
    if sha not in _PATCH:
        diff = _git(repo, "diff", sha + "~1", sha, "--", "src/maze_control", ok=True) or ""
        p = subprocess.run(["git", "-C", repo, "patch-id", "--stable"], input=diff, capture_output=True, text=True)
        _PATCH[sha] = p.stdout.split()[0] if p.stdout.strip() else None
    return _PATCH[sha]


def contains(repo, commit, sha):
    """True if the code at `commit` has the change `sha`: an ancestor, or a commit with the same patch-id."""
    if subprocess.run(["git", "-C", repo, "merge-base", "--is-ancestor", sha, commit], capture_output=True).returncode == 0:
        return True
    pid = _patch_id(repo, sha)
    if pid is None:
        return False
    key = (repo, commit)
    if key not in _HIST:
        revs = _git(repo, "rev-list", "--no-merges", "--since=" + HISTORY_SINCE, commit).split()
        _HIST[key] = {_patch_id(repo, r) for r in revs}
    return pid in _HIST[key]


def changes_in(repo, run, rows):
    """Labels of the counted changes of the run's controller that the run had: CSV rows with a sha its commit
    contains, plus the working-tree edits of its set (by sha if committed later, else by text). None if the run's
    commit is unknown."""
    if run["commit"] is None:
        return None
    out = set()
    for r in rows:
        if r["controller"] == run["ctrl"] and r["class"] in COUNTED and len(r["sha"]) >= 7 \
                and not r["note"].startswith(SAME) and contains(repo, run["commit"], r["sha"]):
            out.add(r["sha"])
    for sha, text in WORKTREE_EDITS.get(run["set"], []):
        out.add(sha or text)
    return out


def confounders(repo, change, before, after, rows):
    """Known differences between the two sides other than the change: board, camera rate, other controller
    changes (from the runs' commits and the working-tree edits), other parts of the same commit (split rows)."""
    notes = []
    if {r["board"] for r in before} != {r["board"] for r in after}:
        notes.append("board changed too")
    rb = [r["rate"] for r in before if np.isfinite(r["rate"])]; ra = [r["rate"] for r in after if np.isfinite(r["rate"])]
    if rb and ra and abs(np.median(rb) - np.median(ra)) > CAMERA_HZ:
        notes.append("camera rate changed too (%.0f -> %.0f Hz)" % (np.median(rb), np.median(ra)))
    sets = {side: [changes_in(repo, r, rows) for r in runs] for side, runs in (("b", before), ("a", after))}
    unknown = [r["name"] for r, s in zip(before + after, sets["b"] + sets["a"]) if s is None]
    if unknown:
        notes.append("other changes not known (no commit for %s)" % ", ".join(unknown))
    else:
        own = {change["sha"]} if change["sha"] else set()
        b = set().union(*sets["b"]); a = set().union(*sets["a"])
        if a - b - own:
            notes.append("other changes too: %s" % ", ".join(sorted(a - b - own)))
        if b - a - own:
            notes.append("before side only: %s" % ", ".join(sorted(b - a - own)))
    if change["sha"]:
        parts = [_part(r["subject"]) for r in rows if r["sha"] == change["sha"] and r["controller"] == change["controller"]
                 and r["class"] in COUNTED and r["subject"] != change["subject"] and not r["note"].startswith(SAME)]
        if parts:
            notes.append("other parts of the same commit too: %s" % ", ".join(parts))
    return "; ".join(notes)


def _part(subject):
    m = re.search(r"\[part: (.*)\]\s*$", subject)
    return m.group(1) if m else subject


def run_numbers(repo, rel, route_of, goal_of):
    """Per run: run_row's numbers (held_time = all held spots of >= 0.5 s within 10 mm) plus the longest held spot
    (fs.stalls 10 mm, 0.5 s) and the tilt-limit share at the max_tilt the run had."""
    rd = rel if os.path.isabs(rel) else os.path.join(repo, rel)
    with open(os.path.join(rd, "summary.yaml")) as f:
        summ = yaml.safe_load(f)
    ctrl, level = summ["controller"], summ["level"]
    route, goal = route_of(level), goal_of(level)
    row = sc.run_row(rd, ctrl, level, route, goal)
    d = fs.load(rd)
    if summ.get("end") == "goal":
        d = sc.trim_at_goal(d, goal)
    held = fs.stalls(d, 10.0, 0.5)
    longest = max(held, key=lambda h: h[1] - h[0]) if held else None
    tilt = sc._either_share(d["tcx"], d["tcy"], max_tilt_of(repo, rd, ctrl, summ.get("notes"))) if "tcx" in d else np.nan
    day, board = board_of(os.path.basename(rd), level)
    rate = summ.get("state_rate_hz")
    return dict(name=os.path.basename(rd), ctrl=ctrl, level=level, end=row["end"], ttg=row["time_to_goal"],
                set=os.path.basename(os.path.dirname(os.path.abspath(rd))), commit=run_commit(repo, rd, summ),
                rate=float(rate) if rate is not None else np.nan,
                held=(longest[1] - longest[0]) if longest else 0.0, held_at=longest[2:4] if longest else None,
                held_total=row["held_time"],
                xt_mean=row["xt_mean"], xt_max=row["xt_max"], tilt=tilt, day=day, board=board)


def _range(values):
    v = [x for x in values if x is not None and np.isfinite(x)]
    if not v:
        return ""
    lo, hi = "%.3g" % min(v), "%.3g" % max(v)
    return lo if lo == hi else "%s-%s" % (lo, hi)


def _side(runs):
    n = {e: sum(r["end"] == e for r in runs) for e in ENDS}
    other = sorted({r["end"] for r in runs} - set(ENDS))
    outcomes = ", ".join(["%s %d" % (e, n[e]) for e in ENDS if n[e]] + ["%s %d" % (e, sum(r["end"] == e for r in runs)) for e in other])
    top = max(runs, key=lambda r: r["held"])
    return dict(n_runs=len(runs), runs=";".join(r["name"] for r in runs), outcomes=outcomes,
                commits=";".join(sorted({r["commit"][:7] if r["commit"] else "?" for r in runs})),
                state_rate_hz=_range([r["rate"] for r in runs]),
                time_to_goal=_range([r["ttg"] for r in runs]), held_max_s=round(float(top["held"]), 1),
                held_max_at="(%.0f, %.0f)" % tuple(top["held_at"]) if top["held_at"] is not None else "",
                held_total_s=_range([r["held_total"] for r in runs]),
                xt_mean=_range([r["xt_mean"] for r in runs]), xt_max=_range([r["xt_max"] for r in runs]),
                tilt_limit_share=_range([r["tilt"] for r in runs]),
                day=";".join(sorted({r["day"] for r in runs})), board=";".join(sorted({r["board"] for r in runs})))


def _paths(cell):
    return [p.strip() for p in cell.split(";") if p.strip()]


def default_route(repo):
    return lambda lv: sc.load_route(os.path.join(repo, "docs", "data", "stage5_2026-12-09", "compare", "routes", lv + ".csv"))


def default_goal(repo):
    return lambda lv: fs.cad(repo, lv)[1]


def before_after(repo, changes_path, out_path, route_of=None, goal_of=None):
    """Rows (and out_path): per change with runs on both sides, per level present on both sides, a 'before' and an
    'after' row. note: every known other difference between the sides (confounders): board, camera rate, other
    controller changes. A row with a note cannot credit the change alone."""
    route_of = route_of or default_route(repo); goal_of = goal_of or default_goal(repo)
    cache, out = {}, []

    def numbers(rel):
        if rel not in cache:
            cache[rel] = run_numbers(repo, rel, route_of, goal_of)
        return cache[rel]

    rows = read_rows(changes_path)
    for ch in rows:
        before, after = _paths(ch["runs_before"]), _paths(ch["runs_after"])
        if not before or not after:
            continue
        b = [numbers(p) for p in before]; a = [numbers(p) for p in after]
        for lv in sorted({r["level"] for r in b} & {r["level"] for r in a}):
            bl = [r for r in b if r["level"] == lv]; al = [r for r in a if r["level"] == lv]
            sb = _side(bl); sa = _side(al)
            note = confounders(repo, ch, bl, al, rows)
            ids = dict(change=ch["sha"], controller=ch["controller"], subject=ch["subject"], **{"class": ch["class"]},
                       level=lv, note=note)
            out += [dict(ids, side="before", **sb), dict(ids, side="after", **sa)]
    write_rows(out_path, out, BA_COLUMNS)
    return out


def main(argv):
    cmd = argv[0] if argv else ""
    if cmd == "skeleton" and len(argv) == 3:
        print("added %d rows" % skeleton(argv[1], argv[2])); return 0
    if cmd == "check" and len(argv) == 4:
        errs = check(*argv[1:4])
        for e in errs:
            print(e)
        if not errs:
            print("ok: %d commits in range, %d rows" % (len(commits(argv[1])), len(read_rows(argv[2]))))
        return 1 if errs else 0
    if cmd == "before_after" and len(argv) == 4:
        rows = before_after(*argv[1:4]); print("%d rows -> %s" % (len(rows), argv[3])); return 0
    if cmd == "counts" and len(argv) == 3:
        n = class_counts(read_rows(argv[1]))
        with open(argv[2]) as f:
            p = param_counts(yaml.safe_load(f))
        for c in CTRLS:
            print(c, " ".join("%s %d/%d" % (k, n[c][k]["main"], n[c][k]["dropped"]) for k in COUNTED),
                  "| params", " ".join("%s %d" % (k, p[c][k]) for k in KINDS))
        return 0
    print(__doc__); return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
