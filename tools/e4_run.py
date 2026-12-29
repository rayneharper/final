#!/usr/bin/env python3
"""E4 batch driver: run the confirmed experiment matrix via e4_batch.

Matrix (confirmed 2026-12-29; see docs/params.md):
  compare_lambda0  e4_lambda0_seed{1..6}         lambda=0   (rest = E3 defaults)
  sweep_vmax       e4_vmax1_seed{1..6}           v_max=1
                   e4_vmax3_seed{1..6}           v_max=3
                   (v_max=2 is the E3 main experiment, reused)
  repeat           e4_repeat_seed1               main config seed 1 (vs e3_seed1)
                   e4_repeat_lambda0_seed1       lambda=0 seed 1 (vs e4_lambda0_seed1)
Total: 20 new runs. Each run reads its config from the command line (e4_batch);
runs execute as separate processes in parallel (-j).

Usage:
  python3 tools/e4_run.py [-j 12] [--only all|lambda0|sweep|repeat] [--force]
"""
import argparse
import concurrent.futures
import os
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_EXE = os.path.join(
    ROOT, "final_ws/install/explore_eval/lib/explore_eval/e4_batch")
DEFAULT_RUNS = os.path.join(ROOT, "out/runs")
DEFAULT_LOG = os.path.join(ROOT, "out/logs/e4_batch.log")

SEEDS = [1, 2, 3, 4, 5, 6]


def build_jobs(only):
    jobs = []

    def add(group, tag, seed, extra):
        if only in ("all", group):
            jobs.append((group, tag, seed, extra))

    for s in SEEDS:
        add("lambda0", f"e4_lambda0_seed{s}", s, ["--lambda", "0"])
    for s in SEEDS:
        add("sweep", f"e4_vmax1_seed{s}", s, ["--v-max", "1"])
    for s in SEEDS:
        add("sweep", f"e4_vmax3_seed{s}", s, ["--v-max", "3"])
    add("repeat", "e4_repeat_seed1", 1, [])
    add("repeat", "e4_repeat_lambda0_seed1", 1, ["--lambda", "0"])
    return jobs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-j", "--jobs", type=int, default=12)
    ap.add_argument("--only", choices=["all", "lambda0", "sweep", "repeat"],
                    default="all")
    ap.add_argument("--exe", default=DEFAULT_EXE)
    ap.add_argument("--runs", default=DEFAULT_RUNS)
    ap.add_argument("--log", default=DEFAULT_LOG)
    ap.add_argument("--force", action="store_true",
                    help="rerun tags that already have metrics.json")
    args = ap.parse_args()

    jobs = build_jobs(args.only)
    os.makedirs(args.runs, exist_ok=True)
    os.makedirs(os.path.dirname(args.log), exist_ok=True)
    lock = threading.Lock()
    logf = open(args.log, "a", encoding="utf-8")

    def emit(text):
        with lock:
            sys.stdout.write(text)
            sys.stdout.flush()
            logf.write(text)
            logf.flush()

    def run_one(job):
        group, tag, seed, extra = job
        rdir = os.path.join(args.runs, tag)
        if not args.force and os.path.exists(os.path.join(rdir, "metrics.json")):
            emit(f"[skip] {tag} (metrics.json exists; use --force to rerun)\n")
            return (tag, 0, True)
        cmd = [args.exe, "--tag", tag, "--seed", str(seed),
               "--runs", args.runs] + extra
        t0 = time.time()
        proc = subprocess.run(cmd, capture_output=True, text=True)
        wall = time.time() - t0
        out = proc.stdout.strip()
        err = proc.stderr.strip()
        msg = f"----- {group}: {tag} (exit {proc.returncode}, wall {wall:.1f} s) -----\n"
        if out:
            msg += out + "\n"
        if err:
            msg += "[stderr] " + err + "\n"
        emit(msg)
        return (tag, proc.returncode, False)

    emit(f"===== E4 batch start: {len(jobs)} job(s), -j {args.jobs}, "
         f"only={args.only}, exe={args.exe} =====\n")
    t0 = time.time()
    failed = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        for tag, rc, skipped in ex.map(run_one, jobs):
            if rc != 0:
                failed.append((tag, rc))
    wall = time.time() - t0
    emit(f"===== E4 batch done: {len(jobs)} job(s), failed={len(failed)}, "
         f"wall={wall:.1f} s =====\n")
    for tag, rc in failed:
        emit(f"FAILED {tag} exit={rc}\n")
    logf.close()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
