#!/usr/bin/env python3
"""Experiments 1-3: compares a baseline CSV with an ArUco CSV. Run inside the venv.

Writes <name>.png and summary.csv into --out. Trials are paired by trial number (same
seed = same injected GPS error), so the test is the Wilcoxon signed-rank test.

  python analyze.py --name exp1_gps_error \
    --baseline results_baseline.csv --aruco results_aruco.csv --out output/exp1_gps_error
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
from scipy.stats import wilcoxon

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True, help="experiment name, used for the image file and title")
ap.add_argument("--baseline", required=True)
ap.add_argument("--aruco", required=True)
ap.add_argument("--out", default=".", help="output folder")
ap.add_argument("--labels", nargs=2, default=["PX4 Land (GPS)", "ArUco + P"],
                metavar=("BASELINE", "ARUCO"))
ap.add_argument("--pad", type=float, default=0.5,
                help="success radius around marker centre (m)")
args = ap.parse_args()

PAD = args.pad
os.makedirs(args.out, exist_ok=True)
b = pd.read_csv(args.baseline)
a = pd.read_csv(args.aruco)
names = list(args.labels)

paired = b.merge(a, on="trial", suffixes=("_b", "_a"))
p = None
if len(paired) >= 6:
    _, p = wilcoxon(paired["error_m_b"], paired["error_m_a"])

rows = []
for name, d in zip(names, (b, a)):
    e = d["error_m"]
    rows.append({"method": name, "trials": len(d),
                 "mean_error_m": e.mean(), "median_error_m": e.median(),
                 "std_error_m": e.std(), "p95_error_m": e.quantile(0.95),
                 "max_error_m": e.max(), f"success_within_{PAD}m_pct": 100 * (e < PAD).mean(),
                 "mean_time_s": d["time_s"].mean(), "fallbacks": int(d["fallback"].sum())})
summary = pd.DataFrame(rows).round(3)
summary["wilcoxon_p"] = [f"{p:.4g}" if p is not None else "", ""]
print(summary.to_string(index=False))
if p is not None:
    print(f"\nWilcoxon signed-rank test on landing error (paired by trial, n = {len(paired)}): p = {p:.4g}")

summary_path = os.path.join(args.out, "summary.csv")
summary.to_csv(summary_path, index=False)

n_txt = f"n = {len(b)}" if len(b) == len(a) else f"n = {len(b)} / {len(a)}"
fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
ax[0].boxplot([b["error_m"], a["error_m"]])
ax[0].set_xticks([1, 2], names)
ax[0].set_ylabel("Landing error (m)")
ax[0].set_title("Distance from marker centre")
ax[1].boxplot([b["time_s"], a["time_s"]])
ax[1].set_xticks([1, 2], names)
ax[1].set_ylabel("Time (s)")
ax[1].set_title("Time from landing start to touchdown")
for name, d, mk in zip(names, (b, a), ("o", "x")):
    ax[2].scatter(d["dx_east_m"], d["dy_north_m"], marker=mk, label=name)
ax[2].add_patch(plt.Circle((0, 0), PAD, fill=False, linestyle="--",
                           label=f"{PAD} m radius"))
ax[2].axhline(0, lw=0.5, color="grey")
ax[2].axvline(0, lw=0.5, color="grey")
ax[2].set_aspect("equal")
ax[2].set_xlabel("East of marker (m)")
ax[2].set_ylabel("North of marker (m)")
ax[2].set_title("Touchdown points (marker at 0,0)")
ax[2].legend()
p_txt = f", Wilcoxon p = {p:.2g}" if p is not None else ""
fig.suptitle(f"{args.name}  ({n_txt} per method{p_txt})")
fig.tight_layout()

img_path = os.path.join(args.out, f"{args.name}.png")
fig.savefig(img_path, dpi=200)
print(f"\nSaved {summary_path} and {img_path}")
