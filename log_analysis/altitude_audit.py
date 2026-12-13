#!/usr/bin/env python3
"""Audit of the PX4 relative altitude in the flight logs of Experiments 1-3. Run inside the venv.

For each flight it compares PX4's relative altitude as MAVSDK reports it (global altitude
minus home altitude, i.e. GLOBAL_POSITION_INT.relative_alt) with the height above the
takeoff point from the local position. In some flights the relative altitude steps by
+-1 m. The original ArUco controller (Exp 1-3, --alt-source px4) used that altitude, so
trials whose offset exceeds 0.3 m are flagged and compared with the rest.

  python log_analysis/altitude_audit.py --logs ~/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/log \
      --results . --out output/px4_altitude_audit
"""
import argparse
import os

import numpy as np
import pandas as pd
from scipy.stats import mannwhitneyu, wilcoxon

from ulog import read

# logs in the audit: every flight up to the true-altitude rerun (2026-10-24 12:29 UTC)
AUDIT_SET = {"2026-10-10": None, "2026-10-20": None, "2026-10-24": "12_29"}
# run, results CSV, day, first log, last log (original runs, PX4 altitude)
RUNS = [
    ("Exp1 baseline", "results_baseline.csv", "2026-10-10", "10_36_05.ulg", "10_47_03.ulg"),
    ("Exp1 ArUco", "results_aruco.csv", "2026-10-10", "10_48_20.ulg", "11_01_19.ulg"),
    ("Exp2 baseline", "results_baseline_wind.csv", "2026-10-20", "19_10_35.ulg", "19_21_51.ulg"),
    ("Exp2 ArUco", "results_aruco_wind.csv", "2026-10-20", "19_41_10.ulg", "19_54_12.ulg"),
    ("Exp3 baseline", "results_baseline_combined.csv", "2026-10-24", "10_17_36.ulg", "10_29_16.ulg"),
    ("Exp3 ArUco", "results_aruco_combined.csv", "2026-10-24", "10_29_59.ulg", "10_42_49.ulg"),
]
WANT = {"vehicle_local_position": ["timestamp", "z"], "vehicle_global_position": ["timestamp", "alt"],
        "home_position": ["timestamp", "alt"]}
NAN = float("nan")


def flight_stats(path):
    d = read(path, WANT)
    lp, gp, hp = d["vehicle_local_position"], d["vehicle_global_position"], d["home_position"]
    if len(lp) < 10 or len(gp) < 10 or len(hp) == 0:
        return None
    t0 = lp[0, 0]
    z0 = np.median(lp[lp[:, 0] < t0 + 1e6, 1])
    height = z0 - lp[:, 1]
    # home altitude valid at each global sample (latest home before it, else the first)
    idx = np.clip(np.searchsorted(hp[:, 0], gp[:, 0], side="right") - 1, 0, len(hp) - 1)
    rel = gp[:, 1] - hp[idx, 1]
    h_at_g = np.interp(gp[:, 0], lp[:, 0], height)
    start = gp[:, 0] < gp[0, 0] + 1e6
    hov = h_at_g > 5.0
    # descent: last moment above (max - 0.3 m) -> first moment below 0.15 m after it
    desc = low = NAN
    hi = np.where(height > height.max() - 0.3)[0]
    if len(hi):
        after = np.where(height[hi[-1]:] < 0.15)[0]
        if len(after):
            desc = (lp[hi[-1] + after[0], 0] - lp[hi[-1], 0]) / 1e6
        # offset between 0.8 and 2.5 m in the final descent (where the handoff is decided)
        sel = (gp[:, 0] > lp[hi[-1], 0]) & (h_at_g > 0.8) & (h_at_g < 2.5)
        if sel.any():
            low = np.median(rel[sel] - h_at_g[sel])
    return {"dur_s": round((lp[-1, 0] - t0) / 1e6, 1), "max_height_m": round(height.max(), 2),
            "rel_alt_at_start_m": round(np.median(rel[start]), 2),
            "hover_rel_alt_m": round(np.median(rel[hov]), 2) if hov.any() else NAN,
            "hover_height_m": round(np.median(h_at_g[hov]), 2) if hov.any() else NAN,
            "hover_offset_m": round(np.median(rel[hov] - h_at_g[hov]), 2) if hov.any() else NAN,
            "home_updates": len(np.unique(hp[:, 1].round(3))),
            "descent_s": round(desc, 1), "low_offset_m": round(low, 2)}


ap = argparse.ArgumentParser()
ap.add_argument("--logs", required=True, help="PX4 log folder (contains one folder per day)")
ap.add_argument("--results", default=".", help="folder with the Exp 1-3 results CSVs")
ap.add_argument("--out", default=".")
args = ap.parse_args()
os.makedirs(args.out, exist_ok=True)

flights = []
for day, before in AUDIT_SET.items():
    for f in sorted(os.listdir(os.path.join(args.logs, day))):
        if f.endswith(".ulg") and (before is None or f < before):
            try:
                s = flight_stats(os.path.join(args.logs, day, f))
            except Exception as e:
                print(f"{day}/{f}: {e}")
                s = None
            flights.append({"day": day, "file": f, **(s or {})})
a = pd.DataFrame(flights)
a.to_csv(os.path.join(args.out, "audit_flights.csv"), index=False)

pd.set_option("display.width", 200)
rows = []
for name, csv, day, f0, f1 in RUNS:
    d = pd.read_csv(os.path.join(args.results, csv))
    g = a[(a.day == day) & (a.file >= f0) & (a.file <= f1)].reset_index(drop=True)
    ok = len(d) == len(g)
    r = np.corrcoef(d.time_s, g.descent_s)[0, 1] if ok else NAN
    print(f"\n== {name}: {len(d)} trials, {len(g)} logs ({f0}..{f1}), corr(trial time, log descent) = {r:.2f}")
    if not ok:
        continue
    d = d.assign(log=g.file.values, hover_off=g.hover_offset_m.values, low_off=g.low_offset_m.values)
    d["affected"] = (d.hover_off.abs() > 0.3) | (d.low_off.abs() > 0.3)
    aff, un = d[d.affected], d[~d.affected]
    print(f"   affected trials (|offset| > 0.3 m): {len(aff)} -> {list(aff.trial)}")
    if len(aff):
        print(aff[["trial", "log", "hover_off", "low_off", "error_m", "dx_east_m", "dy_north_m", "time_s"]].to_string(index=False))
        p = mannwhitneyu(aff.error_m, un.error_m).pvalue if len(aff) >= 2 else NAN
        print(f"   error: affected mean {aff.error_m.mean():.3f} m vs unaffected {un.error_m.mean():.3f} m "
              f"(all {d.error_m.mean():.3f}); Mann-Whitney p = {p:.3g}")
        if d.sigma_m.iloc[0] > 0:
            for lab, s in (("affected", aff), ("unaffected", un)):
                print(f"   {lab}: landing minus GPS error east {(s.dx_east_m - s.gps_err_e_m).mean():+.3f}, "
                      f"north {(s.dy_north_m - s.gps_err_n_m).mean():+.3f}")
    print(f"   max |hover offset| {d.hover_off.abs().max():.2f} m, max |low offset| {d.low_off.abs().max():.2f} m")
    rows.append(d.assign(run=name))
trials = pd.concat(rows)
trials.to_csv(os.path.join(args.out, "audit_trials.csv"), index=False)

print("\nall flights with a ~1 m offset:")
x = a[(a.hover_offset_m.abs() > 0.3) | (a.low_offset_m.abs() > 0.3) | (a.rel_alt_at_start_m.abs() > 0.3)]
print(x[["day", "file", "dur_s", "max_height_m", "rel_alt_at_start_m", "hover_offset_m", "low_offset_m", "descent_s"]].to_string(index=False))
print(f"\nflights: {len(a)}, with height > 5 m: {int((a.max_height_m > 5).sum())}, "
      f"with |hover offset| > 0.3 m: {int((a.hover_offset_m.abs() > 0.3).sum())}")

# Exp 3 ArUco with and without the affected trials
e1 = pd.read_csv(os.path.join(args.results, "results_aruco.csv"))
e2 = pd.read_csv(os.path.join(args.results, "results_aruco_wind.csv"))
b3 = pd.read_csv(os.path.join(args.results, "results_baseline_combined.csv"))
e3 = trials[trials.run == "Exp3 ArUco"]
clean = e3[~e3.affected]


def st(n, d):
    print(f"{n:34} n={len(d):2}  mean {d.error_m.mean():.3f}  std {d.error_m.std():.3f}  median {d.error_m.median():.3f}  "
          f"max {d.error_m.max():.3f}  east {d.dx_east_m.mean():+.3f}  upwind {100 * (d.dx_east_m < 0).mean():.0f}%  "
          f"time {d.time_s.mean():.2f}")


print()
st("Exp1 ArUco (no wind, GPS err)", e1)
st("Exp2 ArUco (wind)", e2)
st("Exp3 ArUco all (wind + GPS err)", e3)
st("Exp3 ArUco unaffected", clean)
st("Exp3 ArUco affected", e3[e3.affected])
print(f"\nExp3 unaffected vs Exp2: Mann-Whitney p = {mannwhitneyu(clean.error_m, e2.error_m).pvalue:.3f}")
print(f"Exp3 all        vs Exp2: Mann-Whitney p = {mannwhitneyu(e3.error_m, e2.error_m).pvalue:.3f}")
bc = b3[b3.trial.isin(clean.trial)]
print(f"Exp3 baseline vs ArUco on the unaffected trials: Wilcoxon p = "
      f"{wilcoxon(bc.error_m.values, clean.error_m.values).pvalue:.3g}")
