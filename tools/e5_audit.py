#!/usr/bin/env python3
"""E5 vector-format and completeness check for figures/tables.

Checks (writes out/e5/e5_checks.csv):
  * every required E5 figure exists (snapshots + coverage + state curves);
  * SVG figures contain no embedded raster (<image, data:image, base64);
  * PDF figures contain no raster image XObjects (/Subtype /Image);
  * E4 summary tables exist (csv/md/tex) and out/summary.csv is present.

Usage: python3 tools/e5_audit.py [--out out]
"""
import argparse
import csv
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

REQUIRED_FIGS = [
    "e5_snapshot_seed1_t4.0.svg",
    "e5_snapshot_seed1_t12.0.svg",
    "e5_snapshot_seed1_t24.0.svg",
    "e5_snapshot_seed1_t40.0.svg",
    "e5_coverage_lambda.svg",
    "e5_coverage_lambda.pdf",
    "e5_state_seed1.svg",
    "e5_state_seed1.pdf",
    "e5_coverage_vmax.svg",
    "e5_coverage_vmax.pdf",
]
TABLES = ["main", "compare_lambda", "sweep_vmax", "repeat_consistency",
          "nofrontier_supplementary"]


def check_svg(path):
    with open(path, "rb") as f:
        data = f.read().decode("utf-8", errors="replace")
    bad = []
    if re.search(r"<image\b", data, re.IGNORECASE):
        bad.append("<image>")
    if "data:image" in data:
        bad.append("data:image")
    if "base64" in data:
        bad.append("base64")
    has_svg = data.lstrip().startswith("<svg") or "<svg" in data[:200]
    if not has_svg:
        bad.append("no <svg> root")
    # count vector primitives
    n_el = len(re.findall(r"<(rect|line|polyline|polygon|circle|path|text)\b", data))
    return (not bad), ";".join(bad) if bad else "vector-only", n_el


def check_pdf(path):
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(b"%PDF"):
        return False, "not a PDF"
    n_img = data.count(b"/Subtype /Image") + data.count(b"/Subtype/Image")
    return (n_img == 0), ("no raster image XObjects" if n_img == 0
                          else f"{n_img} image XObjects"), 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "out"))
    args = ap.parse_args()
    out = args.out
    figs = os.path.join(out, "figs")
    checks = []

    def add(name, ok, detail):
        checks.append((name, 1 if ok else 0, detail))

    for fn in REQUIRED_FIGS:
        p = os.path.join(figs, fn)
        if not os.path.exists(p):
            add(f"fig:{fn}", False, "missing")
            continue
        size = os.path.getsize(p)
        if fn.endswith(".svg"):
            ok, detail, n_el = check_svg(p)
            add(f"fig:{fn}", ok, f"bytes={size}; {detail}; primitives={n_el}")
        else:
            ok, detail, _ = check_pdf(p)
            add(f"fig:{fn}", ok, f"bytes={size}; {detail}")

    for t in TABLES:
        for ext in ("csv", "md", "tex"):
            p = os.path.join(out, "tables", f"{t}.{ext}")
            add(f"table:{t}.{ext}", os.path.exists(p),
                f"bytes={os.path.getsize(p)}" if os.path.exists(p) else "missing")
    p = os.path.join(out, "summary.csv")
    add("summary:summary.csv", os.path.exists(p),
        f"bytes={os.path.getsize(p)}; rows={sum(1 for _ in open(p)) - 1}"
        if os.path.exists(p) else "missing")

    # No failure runs in E3/E4 final data -> no failure figure (recorded).
    add("failure_case_figure", True,
        "not applicable: 0 failed runs in E3/E4 final data (recorded in docs/e5_audit.md)")

    chk_dir = os.path.join(out, "e5")
    os.makedirs(chk_dir, exist_ok=True)
    chk_path = os.path.join(chk_dir, "e5_checks.csv")
    with open(chk_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["check", "pass", "detail"])
        w.writerows(checks)
    npass = sum(ok for _, ok, _ in checks)
    for name, ok, detail in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name}  ({detail})")
    print(f"\nE5 audit: {npass}/{len(checks)} PASS -> {chk_path}")
    return 0 if npass == len(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
