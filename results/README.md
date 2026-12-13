# Results and raw data

All trial-level data, summaries and figures behind the thesis. Every CSV row is one landing
trial as written by `trials.py`; summaries and figures were produced by the analysis scripts in
the repository root. The raw PX4 flight logs (ULog, 5.3 GB) are too large for this repository
and are not included; the tables derived from them are (`04_exp4_wind_controller/error_budget/`,
`06_px4_altitude_audit/`).

## Folder map

| Folder | Contents |
| --- | --- |
| `00_kp_tuning/` | P gain tuning, Kp 0.4 / 0.6 / 0.9 (Kp = 0.9 oscillated: landings 52–194 s) |
| `01_exp1_gps_error/` | GPS error σ = 1.5 m per axis, no wind |
| `02_exp2_wind/` | Gazebo wind 5 m/s from the west, no GPS error |
| `03_exp3_combined/` | Wind 5 m/s from the west + GPS error σ = 1.5 m |
| `04_exp4_wind_controller/` | Exp 4 grid (wind 0/5/10 m/s × P, PI, P + tilt compensation, PI + tilt compensation, n = 20 per cell, σ = 0); `error_budget/` (handoff offset and final-descent drift from PX4 logs); `ki_tuning/` (PI gain choice); `hover_bias_test/` (steady-state bias); `lt/` = Lithuanian figure labels |
| `05_wind_checks/` | Verification that the wind acts on the drone (5 and 10 m/s), plus `summary.csv` |
| `06_px4_altitude_audit/` | Audit of 253 PX4 flight logs for the ±1 m altitude error (`audit_report.txt`) |
| `07_superseded_px4_altitude_aruco/` | First ArUco runs of Exp 1–3 (PX4 altitude) and `gt_rerun_comparison.csv`. Superseded, kept for transparency |
| `08_aborted_runs/` | Runs interrupted by external events (see below). Not used |
| `overview_exp1-3.csv` | Summary statistics of Exp 1–3 in one table |

Each experiment folder contains `results_baseline*.csv` (PX4 GPS landing), `results_aruco_gt_*.csv`
(ArUco + P), `summary.csv`, one figure (error box plot, time box plot, touchdown map) and
`run_info.txt` (conditions).

## CSV columns (`trials.py`)

| Column | Meaning |
| --- | --- |
| `method`, `trial`, `controller`, `kp`, `ki` | method (`baseline` / `aruco`), trial number, controller and gains |
| `sigma_m`, `gps_err_n_m`, `gps_err_e_m` | injected GPS error: σ per axis and this trial's north / east error (m) |
| `dx_east_m`, `dy_north_m`, `error_m` | true touchdown position relative to the marker centre, and its distance (m) |
| `time_s` | from the landing command to PX4's landed detection (s) |
| `fallback` | 1 = marker lost for more than 5 s, PX4 landing took over |
| `telem_restarts`, `alt_fallback` | MAVSDK telemetry streams resubscribed; takeoff check used Gazebo altitude |
| `roll_mean_deg`, `pitch_mean_deg` | mean attitude during the descent |
| `hover_*` | hover-bias test only: hover time, true offset, roll, altitude, controller's measured offset |
| `alt_source` | altitude used by the ArUco controller: `px4` (relative altitude) or `gt` (Gazebo truth) |

Files written by earlier versions of `trials.py` have fewer columns (10, 11, 17 or 23: Kp
tuning, Exp 1–3 baselines and first ArUco runs, Ki tuning, hover test); the missing columns did
not exist yet. The final Exp 1–4 ArUco files have all 24.

## Common setup

- **Simulator:** PX4-Autopilot v1.18.0-beta1 SITL, Gazebo Harmonic 8.15, world `aruco`, vehicle `gz_x500_mono_cam_down`.
- **Methods compared:**
  - **Baseline:** PX4 Land mode, a straight GPS descent.
  - **ArUco + P:** downward camera, ArUco detection, P controller on the marker offset (Kp = 0.4, vmax = 1 m/s). Descends only while centred, then hands over to PX4 Land at 0.8 m.
- **Trial:** take off to 8 m, fly to a point above the marker shifted by the trial's injected GPS error, settle, land.
  - The GPS error is drawn per axis from N(0, σ²) with seed 42, so both methods get identical errors trial by trial (paired design).
- **n = 20** trials per method and condition.
- **Measurements:**
  - **Landing error:** horizontal distance between the drone's true touchdown position (Gazebo ground truth, read 2 s after PX4 reports landed) and the marker centre.
  - **Time:** from the landing command to PX4's landed detection.
  - **Fallback:** marker lost for more than 5 s, so normal PX4 landing took over.
- **Test:** Wilcoxon signed-rank on landing error, paired by trial.
- **Wind:** Gazebo wind set at runtime through the WindEffects system; it acts on the x500 through rotor drag in the motor model.
  - Verified in `05_wind_checks/`: tilt of 3.51° at 5 m/s and 6.91° at 10 m/s, roughly linear in wind speed.
- **Controller altitude:** the ArUco controller uses the true height above the takeoff point (`--alt-source gt`, an ideal rangefinder). See the altitude note below.

## Experiments 1–3 (from `overview_exp1-3.csv`)

| Experiment | Method | Mean error | Std | Median | Max | Within 0.5 m | Mean time | Fallbacks | Wilcoxon p |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 GPS error | PX4 Land (GPS) | 1.551 m | 0.936 | 1.798 | 4.029 | 15 % | 12.99 s | 0 | 1.9e-6 |
| 1 GPS error | ArUco + P | 0.025 m | 0.009 | 0.026 | 0.037 | 100 % | 19.15 s | 0 | |
| 2 Wind | PX4 Land (GPS) | 0.093 m | 0.034 | 0.096 | 0.155 | 100 % | 12.93 s | 0 | 1.9e-4 |
| 2 Wind | ArUco + P | 0.055 m | 0.019 | 0.054 | 0.090 | 100 % | 18.10 s | 0 | |
| 3 Combined | PX4 Land (GPS) | 1.536 m | 0.910 | 1.844 | 3.963 | 15 % | 12.97 s | 0 | 1.9e-6 |
| 3 Combined | ArUco + P | 0.066 m | 0.016 | 0.064 | 0.088 | 100 % | 19.00 s | 0 | |

Comparisons of the ArUco results (Mann-Whitney U):

| Comparison | Errors | p | Reading |
| --- | --- | --- | --- |
| Exp 2 vs Exp 1 | 0.055 vs 0.025 m | 3e-6 | Wind degrades ArUco |
| Exp 3 vs Exp 2 | 0.066 vs 0.055 m | 0.099 | No significant effect of GPS error |

- **Wind direction:** in wind, ArUco touchdowns lie systematically upwind (Exp 2: east offset −0.051 m, 20/20 trials; Exp 3: −0.063 m, 20/20), while GPS landings drift downwind (about +0.08 to 0.09 m).
- **Mechanism, measured directly:** in hover at 8 m the camera reports the marker offset by 0.489 m at 5 m/s and 0.978 m at 10 m/s, matching altitude × tan(roll), which predicts 0.494 m and 0.986 m (`05_wind_checks/summary.csv`).

## Experiment 4: wind × controller (`04_exp4_wind_controller/`)

**Setup:**
- Wind of 0, 5 and 10 m/s from the west; σ = 0; n = 20 per cell; seed 42; Kp = 0.4; controller altitude from Gazebo truth.
- **Controllers:**
  - **P:** the same controller as in Exp 1–3.
  - **PI:** adds an integral term, Ki = 0.1 from `ki_tuning/`, capped so the integral adds at most 0.3 m/s.
  - **P + tilt compensation:** the camera ray is rotated by roll and pitch into the level frame before control.
  - **PI + tilt compensation:** both. Its 3 cells were run on 2026-10-26 in a fresh simulator session with identical settings.
- **Result files:**
  - `summary.csv`: mean with bootstrap 95 % CI, plus Mann-Whitney U against P at the same wind.
  - `exp4_wind_controller.png`: error vs wind, east offset vs wind, touchdown points at 10 m/s, roll vs wind.
- **Run history:** the first 9 cells (2026-10-24) were restarted once between cells because of memory. The 3 PI + tilt compensation cells were run on 2026-10-26 (`run_info.txt`, `run_log.txt`). No cell was split.

**Results** (mean landing error, with mean east offset in brackets; east is the wind direction, negative means upwind):

| Wind | P | PI (Ki 0.1) | P + tilt comp. | PI + tilt comp. |
| --- | --- | --- | --- | --- |
| 0 m/s | 0.022 m (−0.008) | 0.026 m (+0.003) | 0.018 m (+0.002) | 0.029 m (+0.000) |
| 5 m/s | 0.065 m (−0.061, 100 % upwind) | 0.031 m (+0.008) | 0.042 m (+0.038, 95 % downwind) | 0.032 m (−0.003) |
| 10 m/s | 0.120 m (−0.119, 100 % upwind) | 0.027 m (+0.006) | 0.057 m (+0.054, 100 % downwind) | 0.033 m (−0.017) |

Mean landing times at 10 m/s, in the same order: 19.1 / 20.1 / 17.4 / 17.4 s.

**Tests:**
- **0 m/s:** no significant difference between P and the others.
- **5 m/s:** P vs tilt compensation, p = 1e-4. P vs PI, p = 5e-7. Tilt compensation vs PI, p = 0.038.
- **10 m/s:** all three pairs differ, p ≤ 2e-5.
- **Effect of wind within each controller** (Kruskal-Wallis across 0/5/10 m/s): P 5e-12, P + tilt compensation 3e-8, PI 0.48, PI + tilt compensation 0.72.
- **PI + tilt compensation against the others:** vs P p = 9e-7 (5 m/s) and 7e-8 (10 m/s); vs P + tilt compensation 0.042 and 6e-5; vs PI 0.97 and 0.29.

**Error budget (`error_budget/`):** the touchdown east offset is the offset at the 0.8 m handoff plus the drift during the blind PX4 Land phase below 0.8 m (about 1.3–1.5 s). Means in metres:

| Wind | Controller | At handoff | Final-descent drift | Landing |
| --- | --- | --- | --- | --- |
| 5 m/s | P | −0.081 | +0.021 | −0.061 |
| 5 m/s | PI | −0.018 | +0.024 | +0.008 |
| 5 m/s | P + tilt comp. | +0.026 | +0.012 | +0.038 |
| 5 m/s | PI + tilt comp. | −0.014 | +0.013 | −0.003 |
| 10 m/s | P | −0.160 | +0.042 | −0.119 |
| 10 m/s | PI | −0.034 | +0.040 | +0.006 |
| 10 m/s | P + tilt comp. | +0.037 | +0.018 | +0.054 |
| 10 m/s | PI + tilt comp. | −0.042 | +0.025 | −0.017 |

Handoff offset = Gazebo landing offset minus the final-descent displacement from PX4 local
position. The trial-to-log mapping is in `log_analysis/error_budget.py`. A few logs have no
complete final descent; those trials are left out of the drift means.

## Hover-bias test (`04_exp4_wind_controller/hover_bias_test/`)

The drone holds 8 m for 60 s under vision control. The true offset from the marker is averaged
over the last 30 s. n = 3 per cell, σ = 0, Ki = 0.1.

| Wind | P | PI | P + tilt compensation | Prediction altitude × tan(roll) |
| --- | --- | --- | --- | --- |
| 5 m/s | −0.490 m | −0.498 m | +0.011 m | ≈ −0.49 m |
| 10 m/s | −0.991 m | −0.979 m | +0.013 m | ≈ −0.99 m |

- P and PI settle on the tilt-biased point while their own measured error is ≈ 0; tilt compensation removes 98–99 % of the bias.
- This test used PX4 altitude (`--alt-source px4`); the steady-state hover position does not depend on the altitude value.
- The landing errors in these files follow a 60 s hover and are not comparable with the other experiments.

## Notes

- **Altitude note (why the ArUco runs were redone):** PX4's relative altitude, as read via MAVSDK, sometimes steps by ±1.0 m within a flight; this showed up in 12 of 241 flights above 5 m.
  - The log audit (`06_px4_altitude_audit/`) found 6 affected ArUco trials in the first Exp 3 run, 2 in its baseline (not used by PX4 Land), and none in Exp 1–2.
  - This error also caused the takeoff timeouts seen in early Exp 3 attempts.
  - All ArUco runs were therefore repeated with the true altitude. The GPS baselines were reused.
  - Old vs new: `07_superseded_px4_altitude_aruco/gt_rerun_comparison.csv`.
- **Aborted runs (`08_aborted_runs/`), all redone in full, none used:**
  - Exp 2 ArUco after 14 trials: a Windows update restarted WSL.
  - Two Exp 3 baseline attempts (19 and 18 trials): takeoff timeouts caused by the altitude error.
  - The Exp 3 true-altitude rerun after 4 trials: WSL ran out of memory because the Gazebo GUI grew to 5.3 GB.
- **Real-time factor:** PX4 log timestamps vs wall clock show a real-time factor of 0.97–1.01 for all rerun flights.
- **Exp 4 memory:** the headless Gazebo server leaks about 70–90 MB/min, so a cell only starts with at least 1.5 GB available. The 5 m/s P cell (0.065 m) and the Exp 2 rerun (0.055 m) were measured in different simulator sessions under the same conditions (Mann-Whitney p = 0.09).
- **Limitations:**
  - Simulation only.
  - The vision handoff to PX4 Land happens at 0.8 m, and the final descent is blind.
  - PI was tuned at 5 m/s only (Ki ∈ {0.05, 0.1, 0.2}, n = 5 each). The same Ki was used for PI + tilt compensation.
  - PI + tilt compensation was not included in the hover-bias test.
  - Wind acts through rotor drag only (no body drag); steady wind from one direction; no gusts.
  - One marker size and one camera.
  - Hover-bias test with n = 3 per cell.
