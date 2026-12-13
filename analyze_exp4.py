#!/usr/bin/env python3
"""Experiment 4 analysis (wind level x controller). Run inside the venv.

Reads every results_exp4_w<wind>_<controller>.csv in --dir and writes into --out:
  summary.csv               one row per cell
  exp4_wind_controller.png  one image: error vs wind, east offset vs wind,
                            touchdown points at the strongest wind, tilt vs wind
Tests: each controller vs P at the same wind level (Mann-Whitney U, two-sided; with
sigma 0 the trials are not paired). 95 % CI of the mean by bootstrap (10 000 resamples).

  python analyze_exp4.py --dir . --out output/exp4_wind_controller
  python analyze_exp4.py ... --lang lt     # Lithuanian labels
"""
import argparse
import glob
import math
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.stats import mannwhitneyu

ap = argparse.ArgumentParser()
ap.add_argument("--dir", default=".", help="folder with results_exp4_*.csv")
ap.add_argument("--out", default=".", help="output folder")
ap.add_argument("--name", default="exp4_wind_controller")
ap.add_argument("--lang", choices=["en", "lt"], default="en")
ap.add_argument("--handoff", type=float, default=0.8, help="altitude where PX4 takes over (m)")
args = ap.parse_args()

T = {
    "en": {"p": "ArUco + P", "pi": "ArUco + PI",
           "p_tc": "ArUco + P + tilt comp.", "pi_tc": "ArUco + PI + tilt comp.",
           "wind": "Wind speed (m/s)", "err": "Landing error (m)", "east": "East offset of touchdown (m)",
           "east_note": "< 0: upwind", "north": "North of marker (m)", "eastm": "East of marker (m)",
           "roll": "Mean roll during descent (deg)", "a": "Mean landing error (95 % CI)",
           "b": "Mean east offset (wind blows east)", "c": "Touchdown points at {w} m/s",
           "d": "Drone tilt vs wind", "title": "{n}  (n = {k} per cell)"},
    "lt": {"p": "ArUco + P", "pi": "ArUco + PI",
           "p_tc": "ArUco + P + pokrypio komp.", "pi_tc": "ArUco + PI + pokrypio komp.",
           "wind": "Vėjo greitis (m/s)", "err": "Nusileidimo paklaida (m)", "east": "Nusileidimo poslinkis į rytus (m)",
           "east_note": "< 0: prieš vėją", "north": "Į šiaurę nuo žymeklio (m)", "eastm": "Į rytus nuo žymeklio (m)",
           "roll": "Vidutinis posvyris leidžiantis (laipsniai)", "a": "Vidutinė nusileidimo paklaida (95 % PI)",
           "b": "Vidutinis poslinkis į rytus (vėjas pučia į rytus)", "c": "Nusileidimo taškai, vėjas {w} m/s",
           "d": "Drono pokrypis ir vėjas", "title": "{n}  (n = {k} kiekviename langelyje)"},
}[args.lang]
ORDER = ["p", "pi", "p_tc", "pi_tc"]
STYLE = {"p": ("tab:blue", "o"), "pi": ("tab:orange", "^"),
         "p_tc": ("tab:green", "D"), "pi_tc": ("tab:purple", "v")}

frames = []
for f in sorted(glob.glob(os.path.join(args.dir, "results_exp4_w*_*.csv"))):
    m = re.search(r"results_exp4_w([\d.]+)_([a-z0-9_]+)\.csv$", f)
    if not m:
        continue
    d = pd.read_csv(f)
    d["wind"] = float(m.group(1))
    d["ctrl"] = m.group(2)
    frames.append(d)
if not frames:
    raise SystemExit(f"no results_exp4_*.csv in {args.dir}")
data = pd.concat(frames, ignore_index=True)
os.makedirs(args.out, exist_ok=True)

rng = np.random.default_rng(0)
def boot_ci(x, reps=10000):
    x = np.asarray(x)
    means = rng.choice(x, size=(reps, len(x)), replace=True).mean(axis=1)
    return np.percentile(means, [2.5, 97.5])

rows = []
for (w, c), d in data.groupby(["wind", "ctrl"]):
    lo, hi = boot_ci(d.error_m)
    ref = data[(data.wind == w) & (data.ctrl == "p")]
    p_err = p_dx = ""
    if c != "p" and len(ref) >= 5 and len(d) >= 5:
        p_err = f"{mannwhitneyu(d.error_m, ref.error_m).pvalue:.4g}"
        p_dx = f"{mannwhitneyu(d.dx_east_m, ref.dx_east_m).pvalue:.4g}"
    roll = pd.to_numeric(d.roll_mean_deg, errors="coerce").mean()
    rows.append({
        "wind_m_s": w, "controller": c, "trials": len(d),
        "mean_error_m": d.error_m.mean(), "ci95_low_m": lo, "ci95_high_m": hi,
        "std_error_m": d.error_m.std(), "median_error_m": d.error_m.median(),
        "p95_error_m": d.error_m.quantile(0.95), "max_error_m": d.error_m.max(),
        "mean_dx_east_m": d.dx_east_m.mean(), "mean_dy_north_m": d.dy_north_m.mean(),
        "upwind_pct": 100 * (d.dx_east_m < 0).mean(),
        "mean_time_s": d.time_s.mean(), "fallbacks": int(d.fallback.sum()),
        "telem_restarts": int(d.telem_restarts.sum()),
        "alt_fallbacks": int(d.alt_fallback.sum()),
        "roll_mean_deg": roll,
        "pred_bias_handoff_m": args.handoff * math.tan(math.radians(abs(roll))) if not math.isnan(roll) else float("nan"),
        "p_vs_P_error": p_err, "p_vs_P_east": p_dx,
    })
summary = pd.DataFrame(rows)
summary["order"] = summary.controller.map({c: i for i, c in enumerate(ORDER)})
summary = summary.sort_values(["wind_m_s", "order"]).drop(columns="order").round(4)
summary.to_csv(os.path.join(args.out, "summary.csv"), index=False)
pd.set_option("display.width", 250)
print(summary.to_string(index=False))

ctrls = [c for c in ORDER if c in set(data.ctrl)]
winds = sorted(data.wind.unique())
k = data.groupby(["wind", "ctrl"]).size()
n_txt = str(k.iloc[0]) if k.nunique() == 1 else f"{k.min()}-{k.max()}"
fig, ax = plt.subplots(2, 2, figsize=(13, 10))
off = {c: (i - (len(ctrls) - 1) / 2) * 0.12 for i, c in enumerate(ctrls)}  # small x shift
for c in ctrls:
    s = summary[summary.controller == c]
    col, mk = STYLE.get(c, ("k", "o"))
    x = s.wind_m_s + off[c]
    ax[0, 0].errorbar(x, s.mean_error_m, yerr=[s.mean_error_m - s.ci95_low_m, s.ci95_high_m - s.mean_error_m],
                      color=col, marker=mk, capsize=4, label=T.get(c, c))
    ax[0, 1].plot(x, s.mean_dx_east_m, color=col, marker=mk, label=T.get(c, c))
    d = data[data.ctrl == c]
    ax[1, 1].scatter(d.wind + off[c], pd.to_numeric(d.roll_mean_deg, errors="coerce"),
                     color=col, marker=mk, s=18, alpha=0.6, label=T.get(c, c))
    dw = d[d.wind == winds[-1]]
    ax[1, 0].scatter(dw.dx_east_m, dw.dy_north_m, color=col, marker=mk, s=30, alpha=0.8, label=T.get(c, c))
ax[0, 0].set(xlabel=T["wind"], ylabel=T["err"], title=T["a"], xticks=winds)
ax[0, 0].set_ylim(bottom=0)
ax[0, 1].axhline(0, color="grey", lw=0.8)
ax[0, 1].set(xlabel=T["wind"], ylabel=f"{T['east']}  ({T['east_note']})", title=T["b"], xticks=winds)
ax[1, 0].axhline(0, color="grey", lw=0.5)
ax[1, 0].axvline(0, color="grey", lw=0.5)
ax[1, 0].set_aspect("equal", adjustable="datalim")
ax[1, 0].set(xlabel=T["eastm"], ylabel=T["north"], title=T["c"].format(w=f"{winds[-1]:g}"))
ax[1, 1].set(xlabel=T["wind"], ylabel=T["roll"], title=T["d"], xticks=winds)
for a in ax.flat:
    a.grid(alpha=0.3)
    a.legend(fontsize=8)
fig.suptitle(T["title"].format(n=args.name, k=n_txt))
fig.tight_layout()
img = os.path.join(args.out, f"{args.name}.png")
fig.savefig(img, dpi=200)
print(f"\nSaved {os.path.join(args.out, 'summary.csv')} and {img}")
