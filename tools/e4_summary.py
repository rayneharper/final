#!/usr/bin/env python3
"""E4 summary: aggregate out/runs/* into out/summary.csv, auto-generated tables
(CSV + Markdown + LaTeX) under out/tables/, and consistency checks under
out/e4/e4_checks.csv.

Groups (confirmed 2026-12-29):
  main                      e3_seed{1..6}                 (E3 runs reused)
  nofrontier_supplementary  e3_seed{1..6}_nofrontier      (E3, supplementary)
  compare_lambda0           e4_lambda0_seed{1..6}
  sweep_vmax                e4_vmax1_seed* + e4_vmax3_seed* (+ main as v_max=2)
  repeat                    e4_repeat_seed1, e4_repeat_lambda0_seed1

Statistics: mean and SAMPLE standard deviation (n-1). Failed runs are included
with their recorded values and marked by the outcome/success columns.
Wall-clock timing fields (replan_ms_*, minco_ms_*, mpc_ms_*) are machine
dependent and are excluded from the repeat-consistency comparison.
"""
import argparse
import copy
import csv
import json
import math
import os
import statistics

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

SEEDS = [1, 2, 3, 4, 5, 6]
WALL_KEYS = ["replan_ms_mean", "replan_ms_max", "minco_ms_mean", "minco_ms_max",
             "mpc_ms_mean", "mpc_ms_max"]
WALL_LOG_COLS = ["replan_ms"]

SUMMARY_COLS = [
    "group", "tag", "seed", "density", "lambda", "v_max", "r_sense",
    "num_rays", "coverage_threshold", "outcome", "success", "coverage",
    "coverage_aux", "t_cov_threshold", "end_time", "distance", "collisions",
    "min_clearance", "replans", "periodic", "reached_goal", "target_lost",
    "path_conflict", "plan_failure", "traj_end", "switches", "blacklist",
    "stuck_events", "plan_fail_events", "max_speed", "known_free",
    "denom_uninflated", "replay_bad", "traj_plans", "traj_short_skips",
    "minco_opt_calls", "minco_opt_failures", "nonconverged_accepted",
    "traj_check_failures", "minco_retries", "replan_ms_mean", "replan_ms_max",
    "minco_ms_mean", "minco_ms_max", "mpc_solves", "mpc_ms_mean", "mpc_ms_max",
    "traj_vmax", "traj_amax", "traj_planmap_coll", "traj_truth_coll",
    "traj_min_truth_clr", "track_err_rmse", "track_err_max", "valid",
]


def load_run(runs_dir, tag):
    rdir = os.path.join(runs_dir, tag)
    cfg_p = os.path.join(rdir, "config.json")
    met_p = os.path.join(rdir, "metrics.json")
    if not (os.path.exists(cfg_p) and os.path.exists(met_p)):
        return None
    with open(cfg_p, encoding="utf-8") as f:
        cfg = json.load(f)
    with open(met_p, encoding="utf-8") as f:
        met = json.load(f)
    tr = met["triggers"]
    trig_total = sum(tr.values())
    valid = bool(met["replans"] > 0 and trig_total == met["replans"]
                 and met["end_time"] > 0.0
                 and -1e-9 <= met["coverage"] <= 1.0 + 1e-9
                 and met.get("replay_bad", 0) == 0)
    t_cov = met["t_coverage_threshold"]
    row = {
        "tag": tag,
        "seed": met["seed"],
        "density": met["density"],
        "lambda": cfg["selector"]["lambda"],
        "v_max": cfg["minco_mpc"]["weights"]["v_max"],
        "r_sense": cfg["sensor"]["range"],
        "num_rays": cfg["sensor"]["num_rays"],
        "coverage_threshold": cfg["termination"]["coverage_threshold"],
        "outcome": met["outcome"],
        "success": 1 if met["success"] else 0,
        "coverage": met["coverage"],
        "coverage_aux": met["coverage_aux"],
        "t_cov_threshold": t_cov if t_cov is not None else -1.0,
        "t_cov_reached": t_cov is not None,
        "end_time": met["end_time"],
        "distance": met["flight_distance"],
        "collisions": met["collisions"],
        "min_clearance": met["min_clearance"] if met["min_clearance"] is not None else -1.0,
        "replans": met["replans"],
        "periodic": tr["periodic"],
        "reached_goal": tr["reached_goal"],
        "target_lost": tr["target_lost"],
        "path_conflict": tr["path_conflict"],
        "plan_failure": tr["plan_failure"],
        "traj_end": tr["traj_end"],
        "switches": met["target_switches"],
        "blacklist": met["blacklist_count"],
        "stuck_events": met["stuck_blacklist_events"],
        "plan_fail_events": met["plan_failure_events"],
        "max_speed": met["max_speed"],
        "known_free": met["known_free"],
        "denom_uninflated": met["denom_uninflated"],
        "replay_bad": met.get("replay_bad", -1),
        "traj_plans": met["traj_plans"],
        "traj_short_skips": met["traj_short_skips"],
        "minco_opt_calls": met["minco_opt_calls"],
        "minco_opt_failures": met["minco_opt_failures"],
        "nonconverged_accepted": met["nonconverged_accepted"],
        "traj_check_failures": met["traj_check_failures"],
        "minco_retries": met["minco_retries"],
        "replan_ms_mean": met["replan_ms_mean"],
        "replan_ms_max": met["replan_ms_max"],
        "minco_ms_mean": met["minco_ms_mean"],
        "minco_ms_max": met["minco_ms_max"],
        "mpc_solves": met["mpc_solves"],
        "mpc_ms_mean": met["mpc_ms_mean"],
        "mpc_ms_max": met["mpc_ms_max"],
        "traj_vmax": met["traj_vmax"],
        "traj_amax": met["traj_amax"],
        "traj_planmap_coll": met["traj_planmap_collision_samples"],
        "traj_truth_coll": met["traj_truth_collision_samples"],
        "traj_min_truth_clr": met["traj_min_truth_clearance"],
        "track_err_rmse": met["track_err_rmse"],
        "track_err_max": met["track_err_max"],
        "valid": 1 if valid else 0,
    }
    return {"cfg": cfg, "met": met, "row": row}


# ---------- statistics helpers ----------

def mean_std(vals):
    vals = [v for v in vals if v is not None]
    n = len(vals)
    if n == 0:
        return None, None, 0
    mu = sum(vals) / n
    sd = statistics.stdev(vals) if n >= 2 else 0.0
    return mu, sd, n


def fmt_ms(vals, nd):
    mu, sd, n = mean_std(vals)
    if n == 0:
        return "—"
    return f"{mu:.{nd}f} ± {sd:.{nd}f}"


def fmt_ms_int(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return "—"
    mu, sd, n = mean_std(vals)
    if sd == 0.0:
        return str(int(round(mu)))
    return f"{mu:.1f} ± {sd:.1f}"


def fmt_tcov(rows):
    reached = [r["t_cov_threshold"] for r in rows if r["t_cov_reached"]]
    n = len(reached)
    if n == 0:
        return "—"
    s = fmt_ms(reached, 1)
    if n < len(rows):
        s += f" (n={n}/{len(rows)})"
    return s


# ---------- table writers ----------

def tex_escape(s):
    s = str(s)
    s = (s.replace("\\", r"\textbackslash{}").replace("_", r"\_")
         .replace("%", r"\%").replace("&", r"\&").replace("#", r"\#")
         .replace("±", r"$\pm$").replace("–", "--")
         .replace("≥", r"$\geq$").replace("≤", r"$\leq$")
         .replace("λ", r"$\lambda$").replace("−", "-"))
    return s


def write_all_formats(tables_dir, name, title, caption, header, rows, align,
                      notes, hline_before=()):
    """Write csv/md directly; LaTeX inserts \\midrule before given row indices."""
    os.makedirs(tables_dir, exist_ok=True)
    with open(os.path.join(tables_dir, name + ".csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    with open(os.path.join(tables_dir, name + ".md"), "w", encoding="utf-8") as f:
        f.write(f"# {title}\n\n")
        f.write("| " + " | ".join(header) + " |\n")
        f.write("|" + "|".join(["---"] * len(header)) + "|\n")
        for i, r in enumerate(rows):
            if i in hline_before and i > 0:
                f.write("|" + "|".join(["---"] * len(header)) + "|\n")
            f.write("| " + " | ".join(str(c) for c in r) + " |\n")
        if notes:
            f.write("\n" + "\n".join(notes) + "\n")
    colspec = align if align else ("l" + "r" * (len(header) - 1))
    with open(os.path.join(tables_dir, name + ".tex"), "w", encoding="utf-8") as f:
        f.write("% Requires \\usepackage{booktabs}\n")
        f.write("\\begin{table}[htbp]\n\\centering\n")
        f.write(f"\\caption{{{tex_escape(caption)}}}\n")
        f.write(f"\\label{{tab:{tex_escape(name)}}}\n")
        f.write(f"\\begin{{tabular}}{{{colspec}}}\n\\toprule\n")
        f.write(" & ".join(tex_escape(h) for h in header) + " \\\\\n\\midrule\n")
        for i, r in enumerate(rows):
            if i in hline_before and i > 0:
                f.write("\\midrule\n")
            f.write(" & ".join(tex_escape(c) for c in r) + " \\\\\n")
        f.write("\\bottomrule\n\\end{tabular}\n\\end{table}\n")


# ---------- repeat comparison ----------

def flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def compare_metrics(tag_a, tag_b, runs):
    fa = flatten(runs[tag_a]["met"])
    fb = flatten(runs[tag_b]["met"])
    keys = sorted(set(fa) | set(fb))
    compared, mismatches = 0, []
    for k in keys:
        if k == "tag" or k.split(".")[-1] in WALL_KEYS or k in WALL_KEYS:
            continue
        compared += 1
        va, vb = fa.get(k), fb.get(k)
        if va != vb:
            mismatches.append((k, va, vb))
    return compared, mismatches


def compare_log(tag_a, tag_b, runs_dir):
    pa = os.path.join(runs_dir, tag_a, "log.csv")
    pb = os.path.join(runs_dir, tag_b, "log.csv")
    with open(pa, encoding="utf-8") as fa, open(pb, encoding="utf-8") as fb:
        ra = list(csv.reader(fa))
        rb = list(csv.reader(fb))
    res = {"rows_a": len(ra) - 1, "rows_b": len(rb) - 1, "header_equal": ra[0] == rb[0],
           "cells": 0, "mismatch_cells": 0, "max_abs_diff": 0.0, "row_count_equal": len(ra) == len(rb)}
    if not res["header_equal"] or not res["row_count_equal"]:
        return res
    hdr = ra[0]
    skip = {i for i, h in enumerate(hdr) if h in WALL_LOG_COLS}
    for ia in range(1, len(ra)):
        for ic in range(len(hdr)):
            if ic in skip:
                continue
            res["cells"] += 1
            ca, cb = ra[ia][ic], rb[ia][ic]
            if ca != cb:
                res["mismatch_cells"] += 1
            try:
                d = abs(float(ca) - float(cb))
                if d > res["max_abs_diff"]:
                    res["max_abs_diff"] = d
            except ValueError:
                pass
    return res


def strip_tag(cfg):
    """Normalize a config for identity comparison: drop per-run identifiers
    (tag) and per-seed map fields (seed, density)."""
    c = copy.deepcopy(cfg)
    for k in ("tag", "seed", "density"):
        c.pop(k, None)
    return c


# ---------- main ----------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default=os.path.join(ROOT, "out/runs"))
    ap.add_argument("--out", default=os.path.join(ROOT, "out"))
    ap.add_argument("--tables", default=None, help="default <out>/tables")
    args = ap.parse_args()
    runs_dir = args.runs
    out_dir = args.out
    tables_dir = args.tables or os.path.join(out_dir, "tables")
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(tables_dir, exist_ok=True)
    os.makedirs(os.path.join(out_dir, "e4"), exist_ok=True)

    def group_tags(group):
        if group == "main":
            return [f"e3_seed{s}" for s in SEEDS]
        if group == "nofrontier_supplementary":
            return [f"e3_seed{s}_nofrontier" for s in SEEDS]
        if group == "compare_lambda0":
            return [f"e4_lambda0_seed{s}" for s in SEEDS]
        if group == "sweep_vmax":
            return ([f"e4_vmax1_seed{s}" for s in SEEDS]
                    + [f"e4_vmax3_seed{s}" for s in SEEDS])
        if group == "repeat":
            return ["e4_repeat_seed1", "e4_repeat_lambda0_seed1"]
        return []

    all_groups = ["main", "nofrontier_supplementary", "compare_lambda0",
                  "sweep_vmax", "repeat"]
    all_tags = []
    for g in all_groups:
        all_tags += group_tags(g)

    runs = {}
    missing = []
    for tag in all_tags:
        r = load_run(runs_dir, tag)
        if r is None:
            missing.append(tag)
        else:
            runs[tag] = r
            r["row"]["group"] = next(g for g in all_groups if tag in group_tags(g))

    # ---------- out/summary.csv ----------
    summary_path = os.path.join(out_dir, "summary.csv")
    with open(summary_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(SUMMARY_COLS)
        for tag in all_tags:
            if tag not in runs:
                continue
            row = runs[tag]["row"]
            w.writerow([fmt_cell(row.get(c)) for c in SUMMARY_COLS])

    # helper row getters
    def rows_of(tags):
        return [runs[t]["row"] for t in tags if t in runs]

    main_rows = rows_of(group_tags("main"))
    nf_rows = rows_of(group_tags("nofrontier_supplementary"))
    l0_rows = rows_of(group_tags("compare_lambda0"))
    sw1 = rows_of([f"e4_vmax1_seed{s}" for s in SEEDS])
    sw3 = rows_of([f"e4_vmax3_seed{s}" for s in SEEDS])

    # ---------- table: main ----------
    hdr = ["seed", "outcome", "success", "coverage", "t_cov [s]", "end_time [s]",
           "distance [m]", "collisions", "min_clearance [m]", "replans",
           "switches", "blacklist", "max_speed [m/s]"]
    rows = []
    for r in main_rows:
        rows.append([r["seed"], r["outcome"], r["success"], f"{r['coverage']:.4f}",
                     f"{r['t_cov_threshold']:.1f}", f"{r['end_time']:.1f}",
                     f"{r['distance']:.1f}", r["collisions"],
                     f"{r['min_clearance']:.3f}", r["replans"], r["switches"],
                     r["blacklist"], f"{r['max_speed']:.2f}"])
    if main_rows:
        rows.append(["mean ± std", "", f"{sum(r['success'] for r in main_rows)}/{len(main_rows)}",
                     fmt_ms([r["coverage"] for r in main_rows], 4),
                     fmt_tcov(main_rows),
                     fmt_ms([r["end_time"] for r in main_rows], 1),
                     fmt_ms([r["distance"] for r in main_rows], 1),
                     fmt_ms_int([r["collisions"] for r in main_rows]),
                     fmt_ms([r["min_clearance"] for r in main_rows], 3),
                     fmt_ms_int([r["replans"] for r in main_rows]),
                     fmt_ms_int([r["switches"] for r in main_rows]),
                     fmt_ms_int([r["blacklist"] for r in main_rows]),
                     fmt_ms([r["max_speed"] for r in main_rows], 2)])
    write_all_formats(
        tables_dir, "main", "E4 main experiment (lambda=0.5, MINCO+MPC, seeds 1-6)",
        "E4 main experiment: lambda=0.5, MINCO+MPC (E3 runs reused)", hdr, rows,
        "lrrrrrrrrrrrr",
        ["Notes: R_sense=4 m (360 rays), v_max=2 m/s, a_max=u_max=5, L_horizon=3 m,",
         "coverage_threshold=0.95, timeout=300 s; controller MINCO+MPC (E3 settings).",
         "std = sample standard deviation (n-1). t_cov over runs reaching the 0.95 threshold.",
         "Failed runs (if any) are included with their recorded values (see outcome/success)."])

    # ---------- table: compare_lambda ----------
    hdr = ["lambda", "seed", "outcome", "success", "coverage", "t_cov [s]",
           "end_time [s]", "distance [m]", "collisions", "min_clearance [m]",
           "replans", "switches", "blacklist"]
    rows = []
    hl_before = []
    for lam, grp in ((0.5, main_rows), (0.0, l0_rows)):
        hl_before.append(len(rows))
        for r in grp:
            rows.append([lam, r["seed"], r["outcome"], r["success"],
                         f"{r['coverage']:.4f}", f"{r['t_cov_threshold']:.1f}",
                         f"{r['end_time']:.1f}", f"{r['distance']:.1f}",
                         r["collisions"], f"{r['min_clearance']:.3f}",
                         r["replans"], r["switches"], r["blacklist"]])
        if grp:
            rows.append([lam, "mean ± std", "",
                         f"{sum(r['success'] for r in grp)}/{len(grp)}",
                         fmt_ms([r["coverage"] for r in grp], 4), fmt_tcov(grp),
                         fmt_ms([r["end_time"] for r in grp], 1),
                         fmt_ms([r["distance"] for r in grp], 1),
                         fmt_ms_int([r["collisions"] for r in grp]),
                         fmt_ms([r["min_clearance"] for r in grp], 3),
                         fmt_ms_int([r["replans"] for r in grp]),
                         fmt_ms_int([r["switches"] for r in grp]),
                         fmt_ms_int([r["blacklist"] for r in grp])])
    write_all_formats(
        tables_dir, "compare_lambda", "E4 comparison: lambda=0.5 vs lambda=0 (seeds 1-6)",
        "E4 comparison experiment: lambda=0.5 vs lambda=0, same seeds, other parameters fixed",
        hdr, rows, "lrlrrrrrrrrrr",
        ["Notes: lambda=0.5 rows reuse the E3 main runs; lambda=0 rows are e4_lambda0_seed1..6.",
         "All other parameters identical (R_sense=4 m, v_max=2 m/s, MINCO+MPC defaults).",
         "std = sample standard deviation (n-1); failures included with recorded values."],
        hline_before=tuple(hl_before))

    # ---------- table: sweep_vmax ----------
    hdr = ["v_max [m/s]", "seed", "outcome", "success", "coverage", "t_cov [s]",
           "end_time [s]", "distance [m]", "collisions", "min_clearance [m]",
           "max_speed [m/s]", "replans", "switches", "blacklist"]
    rows = []
    hl_before = []
    for vm, grp in ((1.0, sw1), (2.0, main_rows), (3.0, sw3)):
        hl_before.append(len(rows))
        for r in grp:
            rows.append([f"{vm:g}", r["seed"], r["outcome"], r["success"],
                         f"{r['coverage']:.4f}", f"{r['t_cov_threshold']:.1f}",
                         f"{r['end_time']:.1f}", f"{r['distance']:.1f}",
                         r["collisions"], f"{r['min_clearance']:.3f}",
                         f"{r['max_speed']:.2f}", r["replans"], r["switches"],
                         r["blacklist"]])
        if grp:
            rows.append([f"{vm:g}", "mean ± std", "",
                         f"{sum(r['success'] for r in grp)}/{len(grp)}",
                         fmt_ms([r["coverage"] for r in grp], 4), fmt_tcov(grp),
                         fmt_ms([r["end_time"] for r in grp], 1),
                         fmt_ms([r["distance"] for r in grp], 1),
                         fmt_ms_int([r["collisions"] for r in grp]),
                         fmt_ms([r["min_clearance"] for r in grp], 3),
                         fmt_ms([r["max_speed"] for r in grp], 2),
                         fmt_ms_int([r["replans"] for r in grp]),
                         fmt_ms_int([r["switches"] for r in grp]),
                         fmt_ms_int([r["blacklist"] for r in grp])])
    write_all_formats(
        tables_dir, "sweep_vmax", "E4 parameter sweep: v_max = 1 / 2 / 3 m/s (seeds 1-6)",
        "E4 parameter sweep: v_max = 1 / 2 / 3 m/s (lambda=0.5, other parameters fixed)",
        hdr, rows, "rllrrrrrrrrrrr",
        ["Notes: v_max affects the MINCO velocity soft penalty and the post-check bound",
         "(v_max x 1.05); a_max=5 m/s^2, MPC u_max=5 m/s^2 unchanged.",
         "v_max=2 rows reuse the E3 main runs; v_max=1,3 are e4_vmax1/3_seed1..6.",
         "std = sample standard deviation (n-1); failures included with recorded values."],
        hline_before=tuple(hl_before))

    # ---------- table: repeat ----------
    hdr = ["pair", "metrics_fields_compared", "metrics_mismatch_fields",
           "log_rows_compared", "log_cells_compared", "log_mismatch_cells",
           "log_max_abs_diff", "wall_time_excluded", "verdict"]
    rep_rows = []
    pair_defs = [("e3_seed1", "e4_repeat_seed1"),
                 ("e4_lambda0_seed1", "e4_repeat_lambda0_seed1")]
    for ta, tb in pair_defs:
        if ta not in runs or tb not in runs:
            rep_rows.append([f"{ta} vs {tb}", "—", "missing run", "—", "—", "—",
                             "—", "—", "MISSING"])
            continue
        n_cmp, mism = compare_metrics(ta, tb, runs)
        lg = compare_log(ta, tb, runs_dir)
        ok = (not mism and lg["header_equal"] and lg["row_count_equal"]
              and lg["mismatch_cells"] == 0)
        rep_rows.append([
            f"{ta} vs {tb}", n_cmp,
            ",".join(k for k, _, _ in mism) if mism else "0",
            f"{lg['rows_a']} vs {lg['rows_b']}", lg["cells"],
            lg["mismatch_cells"], f"{lg['max_abs_diff']:.3g}",
            "replan_ms_*, minco_ms_*, mpc_ms_*; log col replan_ms",
            "IDENTICAL" if ok else "DIFF"])
    write_all_formats(
        tables_dir, "repeat_consistency", "E4 repeat-consistency check",
        "E4 repeat-consistency check (same configuration run twice)",
        hdr, rep_rows, "lrrrrrrrl",
        ["Notes: deterministic fields must match exactly; wall-clock timing fields are",
         "excluded (machine/parallel-load dependent). log.csv compared cell-by-cell",
         "except the replan_ms column. Pair 2: e4_lambda0_seed1 vs its repeat."])

    # ---------- table: nofrontier supplementary ----------
    hdr = ["seed", "outcome", "success", "coverage", "end_time [s]", "distance [m]",
           "collisions", "min_clearance [m]", "replans", "switches", "blacklist",
           "max_speed [m/s]"]
    rows = []
    for r in nf_rows:
        rows.append([r["seed"], r["outcome"], r["success"], f"{r['coverage']:.4f}",
                     f"{r['end_time']:.1f}", f"{r['distance']:.1f}",
                     r["collisions"], f"{r['min_clearance']:.3f}", r["replans"],
                     r["switches"], r["blacklist"], f"{r['max_speed']:.2f}"])
    if nf_rows:
        rows.append(["mean ± std", "", f"{sum(r['success'] for r in nf_rows)}/{len(nf_rows)}",
                     fmt_ms([r["coverage"] for r in nf_rows], 4),
                     fmt_ms([r["end_time"] for r in nf_rows], 1),
                     fmt_ms([r["distance"] for r in nf_rows], 1),
                     fmt_ms_int([r["collisions"] for r in nf_rows]),
                     fmt_ms([r["min_clearance"] for r in nf_rows], 3),
                     fmt_ms_int([r["replans"] for r in nf_rows]),
                     fmt_ms_int([r["switches"] for r in nf_rows]),
                     fmt_ms_int([r["blacklist"] for r in nf_rows]),
                     fmt_ms([r["max_speed"] for r in nf_rows], 2)])
    write_all_formats(
        tables_dir, "nofrontier_supplementary",
        "Supplementary: natural no-frontier termination (E3, threshold disabled)",
        "Supplementary: no-frontier termination runs (E3, coverage threshold 2.0)",
        hdr, rows, "lrrrrrrrrrrr",
        ["Notes: E3 supplementary runs with coverage_threshold=2.0 to observe the natural",
         "no-frontier termination; E3 runs reused, not part of the E4 main table."])

    # ---------- checks ----------
    checks = []

    def add_check(name, ok, detail):
        checks.append((name, 1 if ok else 0, detail))

    # 1) completeness
    req_files = ["config.json", "metrics.json", "log.csv", "coverage.svg", "final_map.svg"]
    e4_tags = group_tags("compare_lambda0") + group_tags("sweep_vmax") + group_tags("repeat")
    miss_files = []
    for tag in e4_tags:
        for fn in req_files:
            if not os.path.exists(os.path.join(runs_dir, tag, fn)):
                miss_files.append(f"{tag}/{fn}")
    add_check("e4_runs_complete", not missing and not miss_files,
              f"expected={len(all_tags)} loaded={len(runs)} missing_runs={missing} "
              f"missing_files={miss_files[:10]}")

    # 2) config identity: E3 main runs == main config (reference e4_repeat_seed1)
    ref_tag = "e4_repeat_seed1"
    main_cfg_ok = False
    main_cfg_detail = "reference missing"
    if ref_tag in runs:
        ref = strip_tag(runs[ref_tag]["cfg"])
        key_ok = (ref["selector"]["lambda"] == 0.5
                  and ref["minco_mpc"]["weights"]["v_max"] == 2.0
                  and ref["sensor"]["range"] == 4.0
                  and ref["sensor"]["num_rays"] == 360
                  and ref["termination"]["coverage_threshold"] == 0.95
                  and ref["termination"]["timeout"] == 300.0
                  and ref["controller"] == "minco_mpc")
        diffs = []
        for s in SEEDS:
            t = f"e3_seed{s}"
            if t not in runs:
                diffs.append(f"{t}:missing")
                continue
            if strip_tag(runs[t]["cfg"]) != ref:
                diffs.append(t)
        main_cfg_ok = key_ok and not diffs
        main_cfg_detail = (f"ref_key_params_ok={key_ok}; e3_seed1..6_vs_ref_diffs={diffs}")
    add_check("e3_main_config_identity", main_cfg_ok, main_cfg_detail)

    # 3) E4 runs differ from main config only in expected fields
    if ref_tag in runs:
        base = strip_tag(runs[ref_tag]["cfg"])
        exp_bad = []
        for tag in e4_tags:
            if tag not in runs or tag == ref_tag:
                continue
            exp = copy.deepcopy(base)
            if tag.startswith("e4_lambda0_") or tag == "e4_repeat_lambda0_seed1":
                exp["selector"]["lambda"] = 0.0
            if tag.startswith("e4_vmax1_"):
                exp["minco_mpc"]["weights"]["v_max"] = 1.0
            if tag.startswith("e4_vmax3_"):
                exp["minco_mpc"]["weights"]["v_max"] = 3.0
            if strip_tag(runs[tag]["cfg"]) != exp:
                exp_bad.append(tag)
        add_check("e4_configs_as_designed", not exp_bad,
                  f"runs_with_unexpected_config={exp_bad}")
    else:
        add_check("e4_configs_as_designed", False, "reference missing")

    # 4) run integrity (valid flag) for main / lambda0 / sweep / nofrontier
    integ_tags = (group_tags("main") + group_tags("nofrontier_supplementary")
                  + group_tags("compare_lambda0") + group_tags("sweep_vmax"))
    invalid = [t for t in integ_tags if t in runs and not runs[t]["row"]["valid"]]
    add_check("run_integrity_valid", not invalid and not missing,
              f"invalid={invalid}; missing={missing}")

    # 5/6) repeat identity
    for ta, tb in pair_defs:
        if ta in runs and tb in runs:
            _, mism = compare_metrics(ta, tb, runs)
            lg = compare_log(ta, tb, runs_dir)
            ok = (not mism and lg["header_equal"] and lg["row_count_equal"]
                  and lg["mismatch_cells"] == 0)
            add_check(f"repeat_identical_{tb}", ok,
                      f"metrics_mismatch={len(mism)}; log_rows={lg['rows_a']} vs "
                      f"{lg['rows_b']}; log_mismatch_cells={lg['mismatch_cells']}; "
                      f"max_abs_diff={lg['max_abs_diff']:.3g}")
        else:
            add_check(f"repeat_identical_{tb}", False, "missing run")

    checks_path = os.path.join(out_dir, "e4", "e4_checks.csv")
    with open(checks_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["check", "pass", "detail"])
        w.writerows(checks)

    # ---------- stdout report ----------
    print("===== E4 summary =====")
    print(f"runs loaded: {len(runs)}/{len(all_tags)}; missing={missing}")
    print(f"summary: {summary_path}")
    print(f"tables : {tables_dir}/*.{{csv,md,tex}}")
    print("\n-- main (lambda=0.5, E3 reused) --")
    for r in main_rows:
        print(f"  seed{r['seed']}: {r['outcome']} success={r['success']} "
              f"cov={r['coverage']:.4f} t_cov={r['t_cov_threshold']:.1f} "
              f"end={r['end_time']:.1f} dist={r['distance']:.1f} coll={r['collisions']} "
              f"clr={r['min_clearance']:.3f} replans={r['replans']} "
              f"sw={r['switches']} bl={r['blacklist']}")
    print("\n-- compare_lambda0 --")
    for r in l0_rows:
        print(f"  seed{r['seed']}: {r['outcome']} success={r['success']} "
              f"cov={r['coverage']:.4f} t_cov={r['t_cov_threshold']:.1f} "
              f"end={r['end_time']:.1f} dist={r['distance']:.1f} coll={r['collisions']} "
              f"clr={r['min_clearance']:.3f} replans={r['replans']} "
              f"sw={r['switches']} bl={r['blacklist']}")
    print("\n-- sweep_vmax --")
    for vm, grp in ((1.0, sw1), (2.0, main_rows), (3.0, sw3)):
        for r in grp:
            print(f"  v_max={vm:g} seed{r['seed']}: {r['outcome']} success={r['success']} "
                  f"cov={r['coverage']:.4f} t_cov={r['t_cov_threshold']:.1f} "
                  f"end={r['end_time']:.1f} dist={r['distance']:.1f} "
                  f"coll={r['collisions']} clr={r['min_clearance']:.3f} "
                  f"vmax_act={r['max_speed']:.2f} replans={r['replans']} "
                  f"sw={r['switches']} bl={r['blacklist']}")
    print("\n-- checks --")
    for name, ok, detail in checks:
        print(f"  {name}: {'PASS' if ok else 'FAIL'} ({detail})")
    all_ok = all(ok for _, ok, _ in checks)
    print(f"\nE4 checks: {sum(ok for _, ok, _ in checks)}/{len(checks)} PASS")
    return 0 if all_ok else 1


def fmt_cell(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return f"{v:.9g}"
    return v


if __name__ == "__main__":
    raise SystemExit(main())
