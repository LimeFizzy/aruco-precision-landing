#!/usr/bin/env python3
"""Hover-bias test analysis (steady state, Exp 4 supplement). Run inside the venv.

Reads results_hover_w<wind>_<controller>.csv from --dir and writes into --out:
  summary.csv          one row per cell: true hover offset vs the tilt prediction alt*tan(roll)
  exp4_hover_bias.png  true east offset while hovering, per wind level and controller

Expected: without tilt compensation the drone hovers where the TILTED camera sees the marker
centred, i.e. alt*tan(roll) upwind (P and PI alike - the integral drives the measured error
to zero, not the true one); with compensation it hovers over the marker.

  python analyze_hover.py --dir . --out output/exp4_wind_controller/hover [--lang lt]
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

ap = argparse.ArgumentParser()
ap.add_argument("--dir", default=".")
ap.add_argument("--out", default=".")
ap.add_argument("--name", default="exp4_hover_bias")
ap.add_argument("--lang", choices=["en", "lt"], default="en")
args = ap.parse_args()

T = {
    "en": {"p": "ArUco + P", "pi": "ArUco + PI", "p_tc": "ArUco + P + tilt comp.", "pi_tc": "ArUco + PI + tilt comp.",
           "pred": "tilt prediction alt·tan(roll)", "wind": "Wind speed (m/s)",
           "y": "True east offset while hovering (m)  (< 0: upwind)",
           "title": "{n}: steady-state hover at {h:.0f} m (n = {k} per cell, mean ± std)"},
    "lt": {"p": "ArUco + P", "pi": "ArUco + PI", "p_tc": "ArUco + P + pokrypio komp.", "pi_tc": "ArUco + PI + pokrypio komp.",
           "pred": "pokrypio prognozė h·tan(posvyris)", "wind": "Vėjo greitis (m/s)",
           "y": "Tikrasis poslinkis į rytus kabant (m)  (< 0: prieš vėją)",
           "title": "{n}: pastovus kabojimas {h:.0f} m aukštyje (n = {k} langelyje, vidurkis ± st. nuokrypis)"},
}[args.lang]
ORDER = ["p", "pi", "p_tc", "pi_tc"]
COL = {"p": "tab:blue", "pi": "tab:orange", "p_tc": "tab:green", "pi_tc": "tab:purple"}

frames = []
for f in sorted(glob.glob(os.path.join(args.dir, "results_hover_w*_*.csv"))):
    m = re.search(r"results_hover_w([\d.]+)_([a-z0-9_]+)\.csv$", f)
    if m:
        d = pd.read_csv(f)
        d["wind"], d["ctrl"] = float(m.group(1)), m.group(2)
        frames.append(d)
if not frames:
    raise SystemExit(f"no results_hover_*.csv in {args.dir}")
data = pd.concat(frames, ignore_index=True)
for c in ("hover_dx_east_m", "hover_dy_north_m", "hover_roll_deg", "hover_alt_m", "hover_meas_right_m"):
    data[c] = pd.to_numeric(data[c], errors="coerce")
data["pred_dx_m"] = data.hover_alt_m * np.tan(np.radians(data.hover_roll_deg))
os.makedirs(args.out, exist_ok=True)

rows = []
for (w, c), d in data.groupby(["wind", "ctrl"]):
    rows.append({"wind_m_s": w, "controller": c, "trials": len(d),
                 "hover_dx_east_mean_m": d.hover_dx_east_m.mean(), "hover_dx_east_std_m": d.hover_dx_east_m.std(),
                 "hover_dy_north_mean_m": d.hover_dy_north_m.mean(),
                 "pred_tilt_bias_m": d.pred_dx_m.mean(),
                 "dx_minus_pred_m": (d.hover_dx_east_m - d.pred_dx_m).mean(),
                 "measured_right_mean_m": d.hover_meas_right_m.mean(),
                 "hover_roll_deg": d.hover_roll_deg.mean(), "hover_alt_m": d.hover_alt_m.mean(),
                 "landing_error_mean_m": d.error_m.mean(), "fallbacks": int(d.fallback.sum())})
s = pd.DataFrame(rows)
s["o"] = s.controller.map({c: i for i, c in enumerate(ORDER)})
s = s.sort_values(["wind_m_s", "o"]).drop(columns="o").round(4)
s.to_csv(os.path.join(args.out, "summary.csv"), index=False)
pd.set_option("display.width", 250)
print(s.to_string(index=False))

winds = sorted(data.wind.unique())
ctrls = [c for c in ORDER if c in set(data.ctrl)]
wdt = 0.8 / (len(ctrls) + 1)
fig, ax = plt.subplots(figsize=(9, 5.5))
for i, c in enumerate(ctrls):
    r = s[s.controller == c].set_index("wind_m_s").reindex(winds)
    x = np.arange(len(winds)) + (i - (len(ctrls) - 1) / 2) * wdt
    ax.bar(x, r.hover_dx_east_mean_m, wdt, yerr=r.hover_dx_east_std_m, capsize=4, color=COL.get(c), label=T.get(c, c))
for j, w in enumerate(winds):
    pred = data[(data.wind == w) & ~data.ctrl.str.endswith("_tc")].pred_dx_m.mean()
    if not math.isnan(pred):
        ax.hlines(pred, j - 0.45, j + 0.45, colors="k", linestyles="--", label=T["pred"] if j == 0 else None)
ax.axhline(0, color="grey", lw=0.8)
ax.set_xticks(range(len(winds)), [f"{w:g}" for w in winds])
ax.set(xlabel=T["wind"], ylabel=T["y"])
k = data.groupby(["wind", "ctrl"]).size()
ax.set_title(T["title"].format(n=args.name, h=data.hover_alt_m.mean(),
                               k=k.iloc[0] if k.nunique() == 1 else f"{k.min()}-{k.max()}"), fontsize=10)
ax.grid(axis="y", alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
img = os.path.join(args.out, f"{args.name}.png")
fig.savefig(img, dpi=200)
print(f"\nSaved {os.path.join(args.out, 'summary.csv')} and {img}")
