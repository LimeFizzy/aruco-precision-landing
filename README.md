# Vision-based precision landing of a delivery drone (PX4 SITL + Gazebo)

Code for the thesis *Vision-Based Precision Landing System for Package Delivery Drones*
(Vilnius University). It compares PX4's GPS landing (`Land` mode) with a landing guided
by a downward camera and an ArUco marker, under injected GPS error and steady wind, and
compares four marker-tracking controllers: P, PI, P + tilt compensation, PI + tilt compensation.

All trial data, summaries and figures behind the thesis are in [`results/`](results/README.md).

## Environment

| Component | Version |
|---|---|
| OS | Ubuntu 22.04 (WSL2 on Windows 10) |
| PX4-Autopilot | v1.18.0-beta1-994-gfe24ec2280, vehicle `gz_x500_mono_cam_down` |
| Gazebo | Harmonic, gz sim 8.15.0 |
| World and marker | `aruco` world and `arucotag` model from PX4 (`Tools/simulation/gz`), unmodified |
| System Python | 3.10, OpenCV 5.0 (`cv2.aruco`), Gazebo Python bindings (`gz.msgs10`, `gz.transport13`) |
| venv Python | 3.10, packages in `requirements.txt` (`mavsdk` must stay below version 4) |

PX4 parameters changed from default: `COM_RCL_EXCEPT 4`, `NAV_DLL_ACT 0`, `NAV_RCL_ACT 0`.

```bash
chmod +x *.sh   # files uploaded through the GitHub web page are not executable
python3 -m venv venv && venv/bin/pip install -r requirements.txt
```

## How it works

- `vision_bridge.py` (system Python) reads the Gazebo camera and the drone's true pose, detects
  the marker and sends its pixel offset to `trials.py` over UDP (127.0.0.1:5005).
- `trials.py` (venv) runs N landing trials over MAVSDK and writes one CSV row per trial:
  - `baseline`: PX4 `Land` mode;
  - `aruco`: velocity control on the marker offset, with descent only while centred, and
    handoff to PX4 `Land` below 0.8 m;
  - `calibrate`: one-time camera axis calibration, written to `calib.json`.

  Each trial starts 8 m above the marker plus an injected GPS error (normal, σ per axis, fixed
  seed, so both methods get the same errors). The landing error is read from Gazebo ground truth.
- `wind.py` sets a steady wind through Gazebo's WindEffects system. It acts on the x500 through
  rotor drag in the motor model. `wind_check.py` verifies that it tilts the drone.

## Running the experiments

Three terminals:

```bash
./start_sim.sh            # 1: PX4 SITL + Gazebo (headless)
./start_bridge.sh         # 2: vision bridge
source venv/bin/activate  # 3: experiments
python trials.py calibrate --marker 0.0 0.0                    # once
```

| Experiment | Command |
|---|---|
| 1: GPS error, no wind | `python trials.py baseline --marker 0.0 0.0` and `python trials.py aruco --marker 0.0 0.0 --alt-source gt --out results_aruco_gt_exp1.csv`, then `analyze.py` |
| 2: wind 5 m/s, no GPS error | `./run_exp2_wind.sh` |
| 3: wind and GPS error | `./run_exp3_combined.sh` |
| ArUco runs of Exp 1-3 with true altitude (final results) | `./run_rerun_gt.sh` |
| Wind model check | `python wind_check.py --speed 5` (and `--speed 10`) |
| PI gain tuning | `./tune_ki.sh` |
| 4: wind 0/5/10 m/s × 4 controllers | `KI=0.1 ./run_exp4.sh` |
| Steady-state hover bias | `KI=0.1 ./run_hover.sh` |

The first ArUco runs of Exp 1-3 used PX4's relative altitude (`--alt-source px4`), which
sometimes steps by ±1 m. `log_analysis/altitude_audit.py` finds those flights, and
`run_rerun_gt.sh` repeats the ArUco runs with the true altitude (an ideal rangefinder). The
GPS baselines are reused, because PX4 `Land` does not use this altitude.

New runs write to `./output/` (set `OUTPUT=<folder>` to change); the published data is in `results/`. Trial CSVs stay in the
repository folder, and complete runs are skipped, so a stopped script can be started again.

## Analysis

| Script | Input | Output |
|---|---|---|
| `analyze.py` | baseline and ArUco CSV of one experiment | summary, Wilcoxon signed-rank test, figure |
| `analyze_exp4.py` | `results_exp4_*.csv` | summary per cell, Mann-Whitney U vs P, bootstrap 95 % CI, figure (`--lang lt` for Lithuanian labels) |
| `analyze_hover.py` | `results_hover_*.csv` | hover offset vs the tilt prediction h·tan(roll), figure |
| `log_analysis/error_budget.py` | PX4 ULogs + Exp 4 CSVs | landing offset split into handoff offset and final blind-descent drift |
| `log_analysis/altitude_audit.py` | PX4 ULogs + Exp 1-3 CSVs | ±1 m relative-altitude steps per flight and affected trials |

Logs are in `~/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/log/`. Both log tools use the
small ULog reader in `log_analysis/ulog.py` (numpy only).
