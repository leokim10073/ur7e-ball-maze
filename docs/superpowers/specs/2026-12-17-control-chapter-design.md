# Control chapter (v3 website) — short design

Approved by the user on 2026-12-17 from the demo screenshots.

## Intent
The old "Steering the ball" chapter mixed teaching and analysis and had a lot of text. The new "Control" chapter
introduces the three controllers briefly and lets interested readers open the details step by step.

## Design
- Chapter renamed Steer → Control (`#control`; nav, pagers, home links, router updated).
- Top: one-line job, the In/Out/Limits box, three cards (PID, LQR, MPC): a title, one sentence, and the steps each uses.
- "From feedback to MPC": a numbered ladder of five collapsible steps, closed by default:
  0 Feedback, no model (PID) → 1 Modeling → 2 Optimization → 3 Optimal control (LQR) → 4 MPC.
  Each step: key equation(s) with one or two plain sentences, a diagram drawn for the web, and a nested
  "Show the full derivation" with the existing math and the values used on the robot.
- Diagrams are inline SVG in the site's navy drafting-sheet style, using site tokens only. The slide pipeline images
  (`controller_*.png`) are no longer used in this chapter.
- Analysis (corner comparison, strengths and costs, the T1–T7 table) moves to Results, under its own heading, for now.
  Where it should finally live is still open.

## Approaches considered
- PID as step 0 of the ladder (picked): each step adds one idea and the three controllers sit on one line.
- PID only in the overview: purer ladder, but no place for PID's details.

## Left to the builder
Exact copy, SVG geometry, mobile layout (cards and step bodies stack to one column).
