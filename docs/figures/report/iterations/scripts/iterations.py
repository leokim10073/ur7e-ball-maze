"""Per-controller iteration ladders from the stage 5 robot runs (docs/data/stage5_*), read only.

Each controller is compared only with its own earlier versions, not with the other two.
Run from anywhere (needs numpy, matplotlib):

    python3 docs/figures/report/iterations/scripts/iterations.py

Writes ladder_tables.md, data/runs.csv and iter_{pid,lqr,mpc}.png next to this folder.

Definitions
- goal: run_report's end == goal. "goal?" = the run ended on the phantom ball at the L2 goal cell
  (2026-12-07, see docs/real_robot_test_plan.md) with the last real reading 23-27 mm from the goal:
  counted as a goal but flagged. Run 27 (LQR 204354) was a false goal: counted as a failure.
- failure: timeout, or stopped by hand (ctrl-c) after the ball was held.
- void starts (the board never moved, tilt_control not running, ...) are left out (VOID below).
- still: any 1 s window in which the ball stays within 5 mm (the whole window counts).
- duration: time to goal, or the run's length for a failure.
- board (L2 only): B0 as built; B1 after the re-seat at the right-wall trap (2026-12-08 ~16:33);
  B2 after the second adjustment (2026-12-09 ~06:50). L1 is one board throughout.
"""
import csv
import re
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
REPO = Path(__file__).resolve().parents[5]
DATA = REPO / 'docs/data'

VOID = {'235932', '184406', '191251', '191348', '202829', '204522', '200337', '205001',
        '210656', '210710', '211802', '211951', '063255'}
PHANTOM_GOAL = {'200608', '200944', '204630', '205048', '205247'}
FALSE_GOAL = {'204354'}

# (step id, short label, description, [(day/folder, time filter or None, L2 board)])
# A time filter keeps only the run folders whose HHMMSS is in the set.
LADDERS = {
    'pid': [
        ('P0', 'kp 1.4', 'main 15d173e: position PID, kp 1.4, look-ahead 3 cm, no stall integrator',
         [('2026-12-07/pid', {'000120'}, None)]),
        ('P1a', 'stall int.', 'fix/pid-stall-integral b1c8413: kp 2.0 + integrator while stalled (= main after #86)',
         [('2026-12-07/pid_integral', None, None)]),
        ('P1b', 'thresholds', 'fix/pid-stall-thresholds ceac542: P1a with other stall thresholds',
         [('2026-12-07/pid_thresholds', None, None)]),
        ('P1c', 'displacement', 'fix/pid-stall-displacement 2d0245a: stall detected by displacement',
         [('2026-12-07/pid_displacement', None, None)]),
        ('P1', 'main #86', 'main 5ce3942 / 69c341f: kp 2.0, kd 0.66, ki 1.0 stall integrator',
         [('2026-12-07/pid_retest', None, None), ('2026-12-07/pid_L2', None, 'B0'),
          ('2026-12-08/pid_unstick', {'161835'}, 'B0'), ('2026-12-08/pid_fixed', None, 'B1')]),
        ('P2', 'unstick', 'feat/stage5-controller-tuning 3db7ad9: P1 + back-off and run-up when stalled',
         [('2026-12-08/pid_unstick', {'161213', '161519'}, 'B0')]),
        ('P3', 'speed mode', 'PR #101 d4508a5: speed mode along the path, L2 tuning (kv 0.9, v_ref 0.15)',
         [('2026-12-09/pid_pr101', None, 'B1'), ('2026-12-09/pid_pr101_fix2', None, 'B2')]),
        ('P4', 'smoother', '0201727: P3 with max_rate 0.3, kv 0.75',
         [('2026-12-09/pid_smooth', None, 'B2')]),
        ('P5', 'slower', '435a9c6: P4 with v_ref 0.10, a_ref 0.2',
         [('2026-12-09/pid_slow', None, 'B2')]),
        ('P3*', 'P3 on main', 'main de82273 + lab build fix (a7ca002): P3, recorded session 12-09 afternoon',
         [('2026-12-09/pid_record', None, 'B2')]),
    ],
    'lqr': [
        ('L0', 'q_int 0', 'main 5ce3942 / 69c341f: moving reference (#58), v_ref 0.1, integral off',
         [('2026-12-07/lqr', None, None), ('2026-12-07/lqr_retest', None, None),
          ('2026-12-07/lqr_L2', None, 'B0'), ('2026-12-08/lqr', None, 'B0'),
          ('2026-12-08/lqr_fixed', None, 'B1')]),
        ('L1', 'q_int on', 'lqr.yaml q_int 1e4, i_zone 0.03, i_max 3 deg (55bc483): integral always on',
         [('2026-12-08/lqr_qint', None, 'B1')]),
        ('L2', 'stall int.', 'feat/lqr-stall-integrator 104ff7e: integral only below 10 mm/s',
         [('2026-12-08/lqr_stall', None, 'B1')]),
        ('L3', 'stall int. 2', '5093777: integrates below 50 mm/s, holds to 100 mm/s, fades above',
         [('2026-12-09/lqr_stall2', None, 'B2')]),
        ('L3*', 'L3 on main', 'main de82273 + lab build fix (a7ca002): L3, recorded session 12-09 afternoon',
         [('2026-12-09/lqr_record', None, 'B2')]),
    ],
    'mpc': [
        ('M0', 'baseline', 'main 5ce3942 / 69c341f: tracking MPC, corridor slack, v_ref 0.2, no integral',
         [('2026-12-07/mpc', None, None), ('2026-12-07/mpc_L2', None, 'B0'),
          ('2026-12-08/mpc', None, 'B0')]),
        ('M1', 'corridor +2', 'feat/stage5-controller-tuning 3db7ad9: corridor_grow 2 mm',
         [('2026-12-08/mpc_corridor', None, 'B1')]),
        ('M2', 'integral', 'feat/mpc-integral-L2 5217ecc: tilt-bias integral, k_int 2.0, kept across replans',
         [('2026-12-08/mpc_int2', None, 'B1')]),
        ('M3', 'stall rule', '7d63ef6: bias builds only below 30 mm/s, fades above 60 mm/s; max_tilt 4.87 deg',
         [('2026-12-09/mpc_stall', None, 'B2')]),
        ('M3b', 'tilt 4.58', 'M3 with max_tilt 0.080 rad (4.58 deg), working tree, not committed',
         [('2026-12-09/mpc_stall_tilt08', None, 'B2')]),
        ('M4', 'rho_lin 1e3', '4ddf4d6: M3b with the linear corridor-slack weight 1e4 -> 1e3',
         [('2026-12-09/mpc_rho1e3', None, 'B2')]),
        ('M4*', 'M4 on main', 'main de82273 + lab build fix (a7ca002): M4, recorded session 12-09 afternoon',
         [('2026-12-09/mpc_record', None, 'B2')]),
    ],
}


def read_summary(path):
    out = {}
    for line in path.read_text().splitlines():
        m = re.match(r'^(\w[\w.]*):\s*(.*)$', line)
        if m:
            out[m.group(1)] = m.group(2).strip()
    return out


def num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return float('nan')


def still_time(states_csv):
    with open(states_csv) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['t']) for r in rows])
    x = np.array([float(r['x']) for r in rows])
    y = np.array([float(r['y']) for r in rows])
    t = t - t[0]
    still = np.zeros(len(t), bool)
    j = 0
    for i in range(len(t)):
        while j < len(t) and t[j] < t[i] + 1.0:
            j += 1
        if j < len(t) and np.hypot(x[i:j] - x[i], y[i:j] - y[i]).max() < 0.005:
            still[i:j] = True
    dt = np.diff(t, append=t[-1])
    return float((dt * still).sum()), float(t[-1])


def collect():
    runs = []
    for ctrl, steps in LADDERS.items():
        for order, (sid, short, desc, sources) in enumerate(steps):
            for folder, keep, board in sources:
                for d in sorted((DATA / ('stage5_' + folder)).glob('2026*')):
                    hhmmss = d.name[9:15]
                    if hhmmss in VOID or (keep and hhmmss not in keep):
                        continue
                    s = read_summary(d / 'summary.yaml')
                    t_still, length = still_time(d / 'states.csv')
                    end = s.get('end', '')
                    goal = end == 'goal' and hhmmss not in FALSE_GOAL
                    flag = 'phantom' if hhmmss in PHANTOM_GOAL else ('false goal' if hhmmss in FALSE_GOAL else '')
                    t_goal = num(s.get('time_to_goal_s'))
                    dur = t_goal if goal else length
                    runs.append(dict(
                        controller=ctrl, step=sid, order=order, short=short, level=s['level'],
                        board=board if s['level'] == 'L2' else 'L1', run=d.name, day=folder[:10],
                        end=end if not flag else f'{end} ({flag})', goal=goal, phantom=bool(flag == 'phantom'),
                        duration_s=round(dur, 2), still_s=round(min(t_still, dur), 2),
                        wall_hits=int(num(s.get('wall_hits'))), ct_max_mm=round(num(s.get('cross_track_max_mm')), 1),
                        state_hz=round(num(s.get('state_rate_hz')), 1), notes=s.get('notes', '')))
    return runs


def fmt_range(v):
    v = np.asarray(v, float)
    if not len(v):
        return '–'
    if len(v) == 1:
        return f'{v[0]:.1f}'
    return f'{np.median(v):.1f} [{v.min():.1f}–{v.max():.1f}]'


def tables(runs):
    names = {'pid': 'PID', 'lqr': 'LQR', 'mpc': 'MPC'}
    out = ['# Controller iteration ladders (robot, stage 5, 2026-12-07 to 12-09)', '',
           'Generated by `scripts/iterations.py` from `docs/data/stage5_*`. Each controller is compared only with its own '
           'earlier versions. Time = time to goal over the runs that reached it; still = time the ball stayed within 5 mm '
           'for ≥ 1 s, over all runs (failures included, to their end). Medians with [min–max]. '
           'Board B0 / B1 / B2 = L2 board as built / after the 12-08 re-seat / after the 12-09 adjustment. '
           '`?` = goal on the phantom ball (12-07, counted as goal); `30 Hz` = ball state at half rate.', '']
    for ctrl, steps in LADDERS.items():
        out += [f'## {names[ctrl]}', '', '| Step | Change | Level | Board | n | Goal | Time to goal (s) | Still (s) | Wall contacts | Max cross-track (mm) | Notes |',
                '|---|---|---|---|---|---|---|---|---|---|---|']
        for sid, short, desc, _ in steps:
            for lvl in ('L1', 'L2'):
                R = [r for r in runs if r['controller'] == ctrl and r['step'] == sid and r['level'] == lvl]
                for board in sorted({r['board'] for r in R}):
                    B = [r for r in R if r['board'] == board]
                    g = [r for r in B if r['goal']]
                    notes = []
                    if any(r['phantom'] for r in B):
                        notes.append(f"{sum(r['phantom'] for r in B)} goal?")
                    slow = sum(r['state_hz'] < 40 for r in B)
                    if slow:
                        notes.append(f'30 Hz ({slow}/{len(B)})')
                    fails = [r for r in B if not r['goal']]
                    if fails:
                        notes.append('fail: ' + ', '.join(('false goal' if 'false' in r['end'] else r['end']) + f" {r['duration_s']:.0f} s" for r in fails))
                    out.append(f"| {sid} | {desc} | {lvl} | {board if lvl == 'L2' else '–'} | {len(B)} | {len(g)}/{len(B)} | "
                               f"{fmt_range([r['duration_s'] for r in g])} | {fmt_range([r['still_s'] for r in B])} | "
                               f"{fmt_range([r['wall_hits'] for r in B])} | {fmt_range([r['ct_max_mm'] for r in B])} | {'; '.join(notes)} |")
        out.append('')
    return '\n'.join(out)


BOARD_COLOR = {'L1': '#7f7f7f', 'B0': '#d62728', 'B1': '#ff7f0e', 'B2': '#2ca02c'}


def figure(runs, ctrl, path):
    steps = LADDERS[ctrl]
    fig, axs = plt.subplots(2, 1, figsize=(max(7, 1.1 * len(steps) + 2), 7.5), sharex=True)
    for ax, lvl in zip(axs, ('L1', 'L2')):
        for order, (sid, short, _, _) in enumerate(steps):
            R = [r for r in runs if r['controller'] == ctrl and r['step'] == sid and r['level'] == lvl]
            boards = sorted({r['board'] for r in R})
            for k, board in enumerate(boards):
                B = [r for r in R if r['board'] == board]
                x = order + (k - (len(boards) - 1) / 2) * 0.28
                w = 0.26 if len(boards) > 1 else 0.5
                dur = np.median([r['duration_s'] for r in B])
                st = np.median([r['still_s'] for r in B])
                c = BOARD_COLOR[board]
                ax.bar(x, dur - st, w, color=c, alpha=0.55, edgecolor=c)
                ax.bar(x, st, w, bottom=dur - st, color='white', edgecolor=c, hatch='///')
                for j, r in enumerate(B):
                    xx = x + (j - (len(B) - 1) / 2) * min(0.05, w / max(len(B), 1))
                    if r['goal']:
                        ax.plot(xx, r['duration_s'], 'o', ms=5, color='k', mfc='none' if r['phantom'] else 'k')
                    else:
                        ax.plot(xx, r['duration_s'], 'x', ms=7, mew=2, color='#d62728')
                if any(r['state_hz'] < 40 for r in B):
                    ax.text(x, dur + 2, '30 Hz', ha='center', fontsize=7, color='#555')
        ax.set_ylabel(f'{lvl}: duration [s]')
        ax.grid(axis='y', alpha=0.3)
        if not any(r['level'] == lvl and r['controller'] == ctrl for r in runs):
            ax.text(0.5, 0.5, 'no runs', transform=ax.transAxes, ha='center')
    axs[1].set_xticks(range(len(steps)))
    axs[1].set_xticklabels([f'{s[0]}\n{s[1]}' for s in steps], fontsize=8)
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    handles = [Patch(color=BOARD_COLOR[b], alpha=0.55, label=lab) for b, lab in
               [('L1', 'L1 board'), ('B0', 'L2 board B0 (as built)'), ('B1', 'L2 B1 (re-seat 12-08)'), ('B2', 'L2 B2 (adjusted 12-09)')]]
    handles += [Patch(facecolor='white', edgecolor='k', hatch='///', label='median still time'),
                Line2D([], [], marker='o', ls='', color='k', label='run, goal'),
                Line2D([], [], marker='o', ls='', color='k', mfc='none', label='run, goal? (phantom)'),
                Line2D([], [], marker='x', ls='', color='#d62728', mew=2, label='run, failed (to its end)')]
    fig.legend(handles=handles, fontsize=7, ncol=4, loc='lower center')
    axs[0].set_title(f'{ctrl.upper()} iterations on the robot: bar = median duration (solid moving + hatched still)')
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    runs = collect()
    (HERE / 'data').mkdir(exist_ok=True)
    with open(HERE / 'data/runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(runs[0].keys()))
        w.writeheader()
        w.writerows(runs)
    (HERE / 'ladder_tables.md').write_text(tables(runs) + '\n')
    for ctrl in LADDERS:
        figure(runs, ctrl, HERE / f'iter_{ctrl}.png')
    print(f'{len(runs)} runs ->', HERE)


if __name__ == '__main__':
    main()
