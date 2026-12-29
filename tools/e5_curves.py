#!/usr/bin/env python3
"""E5 figures: coverage-time curves and representative state/control curves.

Run with the system python (matplotlib available):
  /usr/bin/python3 tools/e5_curves.py [--runs out/runs] [--figs out/figs]

Outputs (vector SVG + PDF):
  e5_coverage_lambda.{svg,pdf}  coverage vs time, seeds 1-6, lambda=0.5 vs 0
                                (panel a: per-seed curves; panel b: mean +/- std)
  e5_state_seed1.{svg,pdf}      representative run e3_seed1: position, speed,
                                control input and tracking error vs time
  e5_coverage_vmax.{svg,pdf}    supplementary: coverage vs time per v_max
                                (1 / 2 / 3 m/s, seeds 1-6 each)
All figures are data-only plots from log.csv/metrics.json/config.json.
"""
import argparse
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEEDS = [1, 2, 3, 4, 5, 6]


def load_log(run_dir):
    t, cov, px, py, ux, uy, spd, refx, refy = ([] for _ in range(9))
    with open(os.path.join(run_dir, "log.csv"), encoding="utf-8") as f:
        f.readline()
        for line in f:
            if not line:
                continue
            c = line.rstrip("\n").split(",")
            if len(c) < 20:
                continue
            t.append(float(c[0]))
            px.append(float(c[1]))
            py.append(float(c[2]))
            ux.append(float(c[5]))
            uy.append(float(c[6]))
            spd.append(float(c[7]))
            cov.append(float(c[8]))
            refx.append(float(c[18]))
            refy.append(float(c[19]))
    return {
        "t": np.array(t), "cov": np.array(cov), "px": np.array(px), "py": np.array(py),
        "ux": np.array(ux), "uy": np.array(uy), "spd": np.array(spd),
        "refx": np.array(refx), "refy": np.array(refy),
    }


def step_hold(times, values, grid):
    idx = np.searchsorted(times, grid, side="right") - 1
    idx = np.clip(idx, 0, len(values) - 1)
    return values[idx]


def save(fig, figs_dir, name):
    os.makedirs(figs_dir, exist_ok=True)
    for ext in ("svg", "pdf"):
        fig.savefig(os.path.join(figs_dir, f"{name}.{ext}"), bbox_inches="tight")
    plt.close(fig)
    print(f"wrote {name}.svg/.pdf")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default=os.path.join(ROOT, "out/runs"))
    ap.add_argument("--figs", default=os.path.join(ROOT, "out/figs"))
    args = ap.parse_args()
    runs, figs = args.runs, args.figs

    # ---------------- coverage: lambda=0.5 vs lambda=0 ----------------
    lam05 = [load_log(os.path.join(runs, f"e3_seed{s}")) for s in SEEDS]
    lam0 = [load_log(os.path.join(runs, f"e4_lambda0_seed{s}")) for s in SEEDS]

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 3.9))
    ax = axes[0]
    c05 = plt.get_cmap("Blues")(np.linspace(0.45, 0.95, len(SEEDS)))
    c0 = plt.get_cmap("Oranges")(np.linspace(0.45, 0.95, len(SEEDS)))
    for i, (d, col) in enumerate(zip(lam05, c05)):
        ax.plot(d["t"], d["cov"], color=col, lw=1.3,
                label=f"λ=0.5 seed {SEEDS[i]}")
    for i, (d, col) in enumerate(zip(lam0, c0)):
        ax.plot(d["t"], d["cov"], color=col, lw=1.3, ls="--",
                label=f"λ=0 seed {SEEDS[i]}")
    ax.axhline(0.95, color="k", lw=1.0, ls=":", label="threshold 0.95")
    ax.set_xlabel("time t [s]")
    ax.set_ylabel("coverage")
    ax.set_ylim(0.0, 1.0)
    ax.set_title("(a) per-seed coverage vs time")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=6.5, ncol=2, loc="lower right", framealpha=0.9)

    ax = axes[1]
    grids, bands = [], {}
    for name, group, col in (("λ=0.5", lam05, "tab:blue"), ("λ=0", lam0, "tab:orange")):
        T = min(d["t"][-1] for d in group)
        grid = np.arange(0.0, T + 1e-9, 0.5)
        stack = np.stack([step_hold(d["t"], d["cov"], grid) for d in group])
        mu = stack.mean(axis=0)
        sd = stack.std(axis=0, ddof=1)
        ax.plot(grid, mu, color=col, lw=2.0, label=f"{name} mean (n=6)")
        ax.fill_between(grid, mu - sd, mu + sd, color=col, alpha=0.25,
                        label=f"{name} ± 1 std")
    ax.axhline(0.95, color="k", lw=1.0, ls=":")
    ax.set_xlabel("time t [s]")
    ax.set_ylim(0.0, 1.0)
    ax.set_title("(b) mean ± sample std over seeds")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7.5, loc="lower right", framealpha=0.9)

    fig.suptitle("Coverage vs time: λ=0.5 vs λ=0 (MINCO+MPC, R_sense=4 m, "
                 "v_max=2 m/s, threshold 0.95)", fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, figs, "e5_coverage_lambda")

    # ---------------- representative state / control / tracking ----------------
    d = lam05[0]
    with open(os.path.join(runs, "e3_seed1", "metrics.json"), encoding="utf-8") as f:
        met = json.load(f)
    with open(os.path.join(runs, "e3_seed1", "config.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    vmax = cfg["minco_mpc"]["weights"]["v_max"]
    umax = cfg["minco_mpc"]["mpc"]["u_max"]

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 5.6))
    ax = axes[0, 0]
    ax.plot(d["t"], d["px"], lw=1.4, label="x")
    ax.plot(d["t"], d["py"], lw=1.4, label="y")
    ax.set_xlabel("time t [s]")
    ax.set_ylabel("position [m]")
    ax.set_title("(a) actual position")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    ax = axes[0, 1]
    ax.plot(d["t"], d["spd"], lw=1.4, color="tab:red", label="|v|")
    ax.axhline(vmax, color="k", lw=1.0, ls="--", label=f"v_max = {vmax:g} m/s")
    ax.set_xlabel("time t [s]")
    ax.set_ylabel("speed [m/s]")
    ax.set_title("(b) actual speed")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")

    ax = axes[1, 0]
    ax.plot(d["t"], d["ux"], lw=1.2, label="u_x")
    ax.plot(d["t"], d["uy"], lw=1.2, label="u_y")
    ax.axhline(umax, color="k", lw=1.0, ls="--", label=f"±u_max = ±{umax:g} m/s²")
    ax.axhline(-umax, color="k", lw=1.0, ls="--")
    ax.set_xlabel("time t [s]")
    ax.set_ylabel("control input [m/s²]")
    ax.set_title("(c) MPC control input (applied)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")

    ax = axes[1, 1]
    err = np.hypot(d["px"] - d["refx"], d["py"] - d["refy"])
    ax.plot(d["t"], err, lw=1.4, color="tab:purple", label="|p - p_ref|")
    ax.set_xlabel("time t [s]")
    ax.set_ylabel("tracking error [m]")
    ax.set_title(f"(d) tracking error (RMSE={met['track_err_rmse']:.4f} m, "
                 f"max={met['track_err_max']:.4f} m)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")

    fig.suptitle("Representative run e3_seed1 (λ=0.5, seed=1, coverage_threshold): "
                 "state, control and tracking (MINCO+MPC, dt_mpc=0.05 s)", fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, figs, "e5_state_seed1")

    # ---------------- supplementary: coverage vs v_max ----------------
    def mean_tcov(tags):
        vals = []
        for tg in tags:
            with open(os.path.join(runs, tg, "metrics.json"), encoding="utf-8") as f:
                m = json.load(f)
            if m["t_coverage_threshold"] is not None:
                vals.append(m["t_coverage_threshold"])
        return sum(vals) / len(vals) if vals else float("nan")

    tags1 = [f"e4_vmax1_seed{s}" for s in SEEDS]
    tags2 = [f"e3_seed{s}" for s in SEEDS]
    tags3 = [f"e4_vmax3_seed{s}" for s in SEEDS]
    groups = [
        ("v_max=1 m/s", [load_log(os.path.join(runs, t)) for t in tags1], mean_tcov(tags1)),
        ("v_max=2 m/s", lam05, mean_tcov(tags2)),
        ("v_max=3 m/s", [load_log(os.path.join(runs, t)) for t in tags3], mean_tcov(tags3)),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(11.0, 3.5), sharey=True)
    for ax, (title, group, mt) in zip(axes, groups):
        for i, dd in enumerate(group):
            ax.plot(dd["t"], dd["cov"], color="0.65", lw=0.9,
                    label="seeds 1-6" if i == 0 else None)
        T = min(dd["t"][-1] for dd in group)
        grid = np.arange(0.0, T + 1e-9, 0.5)
        stack = np.stack([step_hold(dd["t"], dd["cov"], grid) for dd in group])
        ax.plot(grid, stack.mean(axis=0), color="tab:green", lw=2.0, label="mean")
        ax.axhline(0.95, color="k", lw=1.0, ls=":", label="threshold 0.95")
        ax.set_xlabel("time t [s]")
        ax.set_title(f"{title} (n=6), mean t_cov={mt:.1f} s", fontsize=9)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7.5, loc="lower right")
    axes[0].set_ylabel("coverage")
    axes[0].set_ylim(0.0, 1.0)
    fig.suptitle("Supplementary: coverage vs time for v_max = 1 / 2 / 3 m/s "
                 "(λ=0.5, R_sense=4 m, MINCO+MPC)", fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    save(fig, figs, "e5_coverage_vmax")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
