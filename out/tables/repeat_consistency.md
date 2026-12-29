# E4 repeat-consistency check

| pair | metrics_fields_compared | metrics_mismatch_fields | log_rows_compared | log_cells_compared | log_mismatch_cells | log_max_abs_diff | wall_time_excluded | verdict |
|---|---|---|---|---|---|---|---|---|
| e3_seed1 vs e4_repeat_seed1 | 46 | 0 | 991 vs 991 | 20811 | 0 | 0 | replan_ms_*, minco_ms_*, mpc_ms_*; log col replan_ms | IDENTICAL |
| e4_lambda0_seed1 vs e4_repeat_lambda0_seed1 | 46 | 0 | 1701 vs 1701 | 35721 | 0 | 0 | replan_ms_*, minco_ms_*, mpc_ms_*; log col replan_ms | IDENTICAL |

Notes: deterministic fields must match exactly; wall-clock timing fields are
excluded (machine/parallel-load dependent). log.csv compared cell-by-cell
except the replan_ms column. Pair 2: e4_lambda0_seed1 vs its repeat.
