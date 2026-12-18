# Control chapter (v3 website) — short design

Approved by the user on 2026-12-17 from the demo screenshots.

## Intent
The old "Steering the ball" chapter mixed teaching and analysis and had a lot of text. The new "Control" chapter
introduces the three controllers briefly and lets interested readers open the details step by step.

## Design
- Chapter renamed Steer → Control (`#control`; nav, pagers, home links, router updated).
- Top: one-line job and a block diagram (Route and Ball → Controller → Limits → Arm); the first draft's three
  controller cards and the colour lanes beside the steps were tried and dropped as less clear.
- "From PID to MPC": a numbered ladder of five collapsible steps, closed by default:
  0 PID (feedback, no model) → 1 Modeling → 2 Optimization → 3 LQR (optimal control) → 4 MPC.
  Steps 1 and 2 carry LQR and MPC tags on the right, since both controllers build on them.
  Each step, in order: an "Our twist" line (what is ours, not textbook); key equation(s) with one or two plain
  sentences and a diagram drawn for the web; "Settings we tried" (PID, Modeling, LQR, MPC): per setting, our
  value in gold in the middle and the alternatives we tried on either side, each described by its effect, not by
  run counts, with no source tags; "The math", always shown, with the values used on the robot; and a closed
  "How we tested" block (PID, LQR, MPC: stage-5 version ladders; Modeling: stage 1–3 measurements;
  Optimization: stage-4 offline checks). Only robot and stage-4 offline results; no C231A data.
- Diagrams are inline SVG in the site's navy drafting-sheet style, using site tokens only. The slide pipeline images
  (`controller_*.png`) are no longer used in this chapter.
- Analysis (corner comparison, strengths and costs, the T1–T7 table) moves to Results, under its own heading, for now.
  Where it should finally live is still open.

## Approaches considered
- PID as step 0 of the ladder (picked): each step adds one idea and the three controllers sit on one line.
- PID only in the overview: purer ladder, but no place for PID's details.

## Left to the builder
Exact copy, SVG geometry, mobile layout (cards and step bodies stack to one column).
