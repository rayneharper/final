# E4 main experiment (lambda=0.5, MINCO+MPC, seeds 1-6)

| seed | outcome | success | coverage | t_cov [s] | end_time [s] | distance [m] | collisions | min_clearance [m] | replans | switches | blacklist | max_speed [m/s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | coverage_threshold | 1 | 0.9557 | 49.5 | 49.5 | 44.2 | 0 | 0.495 | 100 | 13 | 1 | 1.76 |
| 2 | coverage_threshold | 1 | 0.9549 | 80.0 | 80.0 | 47.4 | 0 | 0.516 | 161 | 24 | 6 | 1.92 |
| 3 | coverage_threshold | 1 | 0.9608 | 70.0 | 70.0 | 48.3 | 0 | 0.528 | 141 | 13 | 1 | 1.58 |
| 4 | coverage_threshold | 1 | 0.9512 | 86.0 | 86.0 | 49.8 | 0 | 0.521 | 173 | 21 | 3 | 1.70 |
| 5 | coverage_threshold | 1 | 0.9550 | 48.5 | 48.5 | 44.4 | 0 | 0.517 | 98 | 20 | 0 | 1.64 |
| 6 | coverage_threshold | 1 | 0.9510 | 36.0 | 36.0 | 31.4 | 0 | 0.522 | 73 | 13 | 0 | 1.60 |
| mean ± std |  | 6/6 | 0.9548 ± 0.0036 | 61.7 ± 19.9 | 61.7 ± 19.9 | 44.2 ± 6.7 | 0 | 0.516 ± 0.012 | 124.3 ± 39.8 | 17.3 ± 4.9 | 1.8 ± 2.3 | 1.70 ± 0.13 |

Notes: R_sense=4 m (360 rays), v_max=2 m/s, a_max=u_max=5, L_horizon=3 m,
coverage_threshold=0.95, timeout=300 s; controller MINCO+MPC (E3 settings).
std = sample standard deviation (n-1). t_cov over runs reaching the 0.95 threshold.
Failed runs (if any) are included with their recorded values (see outcome/success).
