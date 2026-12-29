# Supplementary: natural no-frontier termination (E3, threshold disabled)

| seed | outcome | success | coverage | end_time [s] | distance [m] | collisions | min_clearance [m] | replans | switches | blacklist | max_speed [m/s] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | no_frontier | 1 | 0.9966 | 82.0 | 73.1 | 0 | 0.495 | 165 | 17 | 1 | 1.90 |
| 2 | no_frontier | 1 | 0.9975 | 103.0 | 65.1 | 0 | 0.516 | 207 | 30 | 6 | 1.92 |
| 3 | no_frontier | 1 | 0.9998 | 121.5 | 84.1 | 0 | 0.523 | 244 | 20 | 1 | 1.58 |
| 4 | no_frontier | 1 | 0.9984 | 137.5 | 88.8 | 0 | 0.521 | 276 | 27 | 3 | 1.70 |
| 5 | no_frontier | 1 | 0.9982 | 103.0 | 87.8 | 0 | 0.514 | 207 | 25 | 0 | 1.64 |
| 6 | no_frontier | 1 | 0.9944 | 87.5 | 73.0 | 0 | 0.522 | 176 | 21 | 0 | 1.60 |
| mean ± std |  | 6/6 | 0.9975 ± 0.0018 | 105.8 ± 20.8 | 78.7 ± 9.6 | 0 | 0.515 ± 0.011 | 212.5 ± 41.6 | 23.3 ± 4.8 | 1.8 ± 2.3 | 1.72 ± 0.15 |

Notes: E3 supplementary runs with coverage_threshold=2.0 to observe the natural
no-frontier termination; E3 runs reused, not part of the E4 main table.
