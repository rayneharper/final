# E4 comparison: lambda=0.5 vs lambda=0 (seeds 1-6)

| lambda | seed | outcome | success | coverage | t_cov [s] | end_time [s] | distance [m] | collisions | min_clearance [m] | replans | switches | blacklist |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.5 | 1 | coverage_threshold | 1 | 0.9557 | 49.5 | 49.5 | 44.2 | 0 | 0.495 | 100 | 13 | 1 |
| 0.5 | 2 | coverage_threshold | 1 | 0.9549 | 80.0 | 80.0 | 47.4 | 0 | 0.516 | 161 | 24 | 6 |
| 0.5 | 3 | coverage_threshold | 1 | 0.9608 | 70.0 | 70.0 | 48.3 | 0 | 0.528 | 141 | 13 | 1 |
| 0.5 | 4 | coverage_threshold | 1 | 0.9512 | 86.0 | 86.0 | 49.8 | 0 | 0.521 | 173 | 21 | 3 |
| 0.5 | 5 | coverage_threshold | 1 | 0.9550 | 48.5 | 48.5 | 44.4 | 0 | 0.517 | 98 | 20 | 0 |
| 0.5 | 6 | coverage_threshold | 1 | 0.9510 | 36.0 | 36.0 | 31.4 | 0 | 0.522 | 73 | 13 | 0 |
| 0.5 | mean ± std |  | 6/6 | 0.9548 ± 0.0036 | 61.7 ± 19.9 | 61.7 ± 19.9 | 44.2 ± 6.7 | 0 | 0.516 ± 0.012 | 124.3 ± 39.8 | 17.3 ± 4.9 | 1.8 ± 2.3 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.0 | 1 | coverage_threshold | 1 | 0.9557 | 85.0 | 85.0 | 49.9 | 0 | 0.553 | 171 | 21 | 2 |
| 0.0 | 2 | coverage_threshold | 1 | 0.9632 | 83.0 | 83.0 | 48.6 | 0 | 0.515 | 167 | 27 | 6 |
| 0.0 | 3 | coverage_threshold | 1 | 0.9517 | 74.0 | 74.0 | 58.3 | 0 | 0.519 | 149 | 27 | 2 |
| 0.0 | 4 | coverage_threshold | 1 | 0.9519 | 69.0 | 69.0 | 48.7 | 0 | 0.544 | 139 | 25 | 1 |
| 0.0 | 5 | coverage_threshold | 1 | 0.9518 | 69.5 | 69.5 | 44.3 | 0 | 0.532 | 140 | 25 | 1 |
| 0.0 | 6 | coverage_threshold | 1 | 0.9519 | 68.5 | 68.5 | 46.7 | 0 | 0.552 | 138 | 29 | 7 |
| 0.0 | mean ± std |  | 6/6 | 0.9544 ± 0.0046 | 74.8 ± 7.4 | 74.8 ± 7.4 | 49.4 ± 4.8 | 0 | 0.536 ± 0.017 | 150.7 ± 14.8 | 25.7 ± 2.7 | 3.2 ± 2.6 |

Notes: lambda=0.5 rows reuse the E3 main runs; lambda=0 rows are e4_lambda0_seed1..6.
All other parameters identical (R_sense=4 m, v_max=2 m/s, MINCO+MPC defaults).
std = sample standard deviation (n-1); failures included with recorded values.
