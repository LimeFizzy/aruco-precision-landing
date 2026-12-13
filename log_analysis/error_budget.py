#!/usr/bin/env python3
"""Experiment 4 error budget from the PX4 flight logs (one ULog per trial). Run inside the venv.

East is the wind direction. For every trial:
  final_drift  = horizontal displacement (PX4 local position) from the 0.8 m handoff to
                 touchdown (height < 0.05 m), i.e. the blind PX4 Land phase
  handoff_dx   = true east offset at the handoff = landing offset - final drift
  landing_dx   = Gazebo ground-truth touchdown offset (from results_exp4_*.csv)
Trials are matched to logs by time: each cell's logs lie in its time window (UTC, from
run_log.txt), one log per trial, in order.

  python log_analysis/error_budget.py --logs ~/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/log \
      --results . --out output/exp4_wind_controller/error_budget
"""
import argparse
import os

import numpy as np
import pandas as pd
from scipy.stats import wilcoxon

from ulog import read

HANDOFF = 0.8  # m, where the ArUco controller hands over to PX4 Land
NAN = float("nan")

# day, wind (m/s), controller, first log, end of window (exclusive). The w5 p_tc window
# starts at 14_28_00: its first flight (14_28_19) was logged a few s before run_log's time.
CELLS = [
    ("2026-10-24", 0, "p", "13_24_01", "13_36_40"), ("2026-10-24", 0, "pi", "13_36_40", "13_49_19"),
    ("2026-10-24", 0, "p_tc", "13_49_19", "14_01_58"), ("2026-10-24", 5, "p", "14_02_03", "14_14_57"),
    ("2026-10-24", 5, "pi", "14_14_57", "14_27_56"), ("2026-10-24", 5, "p_tc", "14_28_00", "14_41_24"),
    ("2026-10-24", 10, "p", "14_41_29", "14_55_13"), ("2026-10-24", 10, "pi", "14_55_13", "15_09_37"),
    ("2026-10-24", 10, "p_tc", "15_09_37", "15_23_08"),
    ("2026-10-26", 0, "pi_tc", "18_04_00", "18_17_24"), ("2026-10-26", 5, "pi_tc", "18_17_24", "18_30_13"),
    ("2026-10-26", 10, "pi_tc", "18_30_13", "18_43_38"),
]


def final_drift(path):
    """height_max, final-descent time and east / north displacement from HANDOFF to touchdown
    (NaN when the log has no complete final descent)."""
    out = dict.fromkeys(["height_max_m", "t_final_s", "drift_east_m", "drift_north_m"], NAN)
    a = read(path, {"vehicle_local_position": ["timestamp", "x", "y", "z"]})["vehicle_local_position"]
    if len(a) < 50:
        return out
    z0 = np.median(a[a[:, 0] < a[0, 0] + 1e6, 3])  # ground level: first second of the log
    h = z0 - a[:, 3]
    out["height_max_m"] = round(h.max(), 2)
    top = np.where(h > h.max() - 0.3)[0][-1]       # start of the final descent
    rest = np.arange(top, len(a))
    below, td = rest[h[rest] < HANDOFF], rest[h[rest] < 0.05]
    if len(below) == 0 or len(td) == 0:
        return out
    i0, i1 = below[0], td[0]
    out.update({"t_final_s": round((a[i1, 0] - a[i0, 0]) / 1e6, 2),
                "drift_east_m": round(a[i1, 2] - a[i0, 2], 4), "drift_north_m": round(a[i1, 1] - a[i0, 1], 4)})
    return out


ap = argparse.ArgumentParser()
ap.add_argument("--logs", required=True, help="PX4 log folder (contains one folder per day)")
ap.add_argument("--results", default=".", help="folder with results_exp4_w<wind>_<controller>.csv")
ap.add_argument("--out", default=".")
args = ap.parse_args()
os.makedirs(args.out, exist_ok=True)

rows = []
for day, w, c, first, end in CELLS:
    folder = os.path.join(args.logs, day)
    files = sorted(f for f in os.listdir(folder) if f.endswith(".ulg") and first <= f[:8] < end)
    r = pd.read_csv(os.path.join(args.results, f"results_exp4_w{w}_{c}.csv"))
    if len(files) != len(r):
        raise SystemExit(f"w{w} {c}: {len(files)} logs but {len(r)} trials - check the time window")
    for f, landing_dx in zip(files, r.dx_east_m):
        d = final_drift(os.path.join(folder, f))
        if np.isnan(d["drift_east_m"]):
            print(f"{day}/{f}: no complete final descent in the log - trial left out of the drift means")
        rows.append({"file": f, **d, "t": f[:8], "landing_dx": landing_dx,
                     "handoff_dx": landing_dx - d["drift_east_m"], "wind": w, "ctrl": c})
x = pd.DataFrame(rows)
x.to_csv(os.path.join(args.out, "exp4_trials_handoff_and_final_drift.csv"), index=False)

t = x.groupby(["wind", "ctrl"]).agg(
    trials=("file", "count"), handoff_east_m=("handoff_dx", "mean"), handoff_sd=("handoff_dx", "std"),
    final_drift_east_m=("drift_east_m", "mean"), drift_sd=("drift_east_m", "std"),
    landing_east_m=("landing_dx", "mean"), final_descent_s=("t_final_s", "mean")).round(4).reset_index()
t.to_csv(os.path.join(args.out, "error_budget_summary.csv"), index=False)
pd.set_option("display.width", 200)
print("error budget (east, m): handoff offset + final-descent drift = landing offset")
print(t.to_string(index=False))
print("\nhandoff offset vs 0 (Wilcoxon signed-rank):")
for (w, c), g in x[x.wind > 0].groupby(["wind", "ctrl"]):
    h = g.handoff_dx.dropna()
    print(f"  w{w:<2} {c:5} n = {len(h)}  p = {wilcoxon(h).pvalue:.3g}")
