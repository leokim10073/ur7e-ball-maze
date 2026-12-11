| Platform | Level | Controller | Config | Goal / runs | Time mean ± std (s) | Time median (s) | Wall hits / run, sim truth | Wall hits / run, perception | Max corridor excursion (mm) | Max tilt cmd (°) | Replans / run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| sim | L2 | pid | pid.yaml | 4 / 5 (80%) | 15.80 ± 2.46 | 14.94 | 14.6 ± 8.8 | 15.8 ± 9.6 | 5.9 | 4.6 | 13.0 |
| sim | L2 | lqr | lqr.yaml | 5 / 5 (100%) | 12.82 ± 1.05 | 12.66 | 4.8 ± 1.1 | 5.0 ± 1.4 | 5.3 | 4.5 | 6.4 |
| sim | L2 | mpc | mpc.yaml | 5 / 5 (100%) | 11.64 ± 0.33 | 11.71 | 0.6 ± 0.9 | 0.8 ± 0.8 | 3.8 | 4.6 | 2.2 |
