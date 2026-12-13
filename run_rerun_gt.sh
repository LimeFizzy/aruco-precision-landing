#!/usr/bin/env bash
# Reruns the ArUco halves of Experiments 1-3 with the controller altitude from Gazebo truth
# (--alt-source gt, an ideal rangefinder), so every ArUco result uses the same altitude as
# Exp 4. The GPS baselines are reused (PX4 Land does not use this altitude; log audit: no
# affected baseline trials in Exp 1-2). Same seed, Kp and wind as the originals, so the
# Wilcoxon pairing with the baselines still holds. Terminal 3, simulation + bridge running.
#   ./run_rerun_gt.sh                  # ~45 min (3 x 20 ArUco trials)
# Output per experiment: $OUTPUT/<name>/gt_altitude/ (CSV, summary.csv, <name>_gt.png) and
# $OUTPUT/gt_rerun_comparison.csv (original vs rerun ArUco). Originals are untouched.
# Complete runs are skipped, so after a crash just start it again; a partial run is moved
# to <name>/gt_altitude/aborted/ and rerun from trial 1.
set -euo pipefail

N=${N:-20}
KP=${KP:-0.4}
SEED=${SEED:-42}
WIND_FROM=${WIND_FROM:-270}
STALL=${STALL:-420}
MARKER="0.0 0.0"

L=$(cd "$(dirname "$0")" && pwd)
D=${OUTPUT:-$L/output}
PY=$L/venv/bin/python
SYS=/usr/bin/python3
cd "$L"

# name | wind m/s | GPS sigma | rerun CSV | existing baseline CSV
RUNS=(
  "exp1_gps_error|0|1.5|results_aruco_gt_exp1.csv|$L/results_baseline.csv"
  "exp2_wind|5|0|results_aruco_gt_exp2.csv|$L/results_baseline_wind.csv"
  "exp3_combined|5|1.5|results_aruco_gt_exp3.csv|$L/results_baseline_combined.csv"
)

fail() { echo "STOP: $*" >&2; exit 1; }
rows() { if [ -f "$1" ]; then echo $(( $(wc -l < "$1") - 1 )); else echo 0; fi; }
mem_avail() { awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo; }  # MB
MEM_MIN_START=${MEM_MIN_START:-1500}
MEM_MIN_RUN=${MEM_MIN_RUN:-300}

# ---- checks before anything is changed ----
pgrep -f "px4_sitl_default/bin/px4" >/dev/null || fail "PX4 simulation not running (Terminal 1: ./start_sim.sh)"
pgrep -f "gz sim" >/dev/null || fail "Gazebo not running (Terminal 1)"
pgrep -f "vision_bridge.py" >/dev/null || fail "vision_bridge.py not running (Terminal 2: ./start_bridge.sh)"
pgrep -f "trials.py|wind_check.py|mavsdk_server" >/dev/null && \
  fail "trials.py / wind_check.py / mavsdk_server still running (pkill -f mavsdk_server; pkill -f trials.py)"
[ -f calib.json ] || fail "calib.json missing (run trials.py calibrate)"
[ "$(mem_avail)" -ge "$MEM_MIN_START" ] || fail "only $(mem_avail) MB memory available (< $MEM_MIN_START MB). Restart the simulation: ./start_sim.sh"
for r in "${RUNS[@]}"; do
  IFS='|' read -r name _ _ _ base <<< "$r"
  [ -f "$base" ] || fail "baseline $base missing"
  mkdir -p "$D/$name/gt_altitude/aborted"
done

LOG=$D/gt_rerun_log.txt
exec > >(tee -a "$LOG") 2>&1
trap '$SYS wind.py clear || echo "WARNING: could not clear the wind"' EXIT

stop_pid() {
  pkill -TERM -P "$1" 2>/dev/null || true
  kill -TERM "$1" 2>/dev/null || true
  sleep 3
  pkill -KILL -P "$1" 2>/dev/null || true
  kill -KILL "$1" 2>/dev/null || true
}
run_trials() {  # <csv> <trials.py args...>
  local out=$1; shift
  $PY trials.py "$@" --out "$out" &
  local pid=$! last=-1 since=$SECONDS r
  while kill -0 "$pid" 2>/dev/null; do
    r=$(rows "$out")
    if [ "$r" -ge "$N" ]; then
      sleep 20
      if kill -0 "$pid" 2>/dev/null; then
        echo "(trials.py did not exit after the last trial - stopping it)"
        stop_pid "$pid"
      fi
      break
    fi
    if [ "$r" -ne "$last" ]; then
      last=$r; since=$SECONDS
    elif [ $((SECONDS - since)) -gt "$STALL" ]; then
      echo "(no new trial for ${STALL} s - trials.py crashed or is stuck; stopping it)"
      stop_pid "$pid"
      break
    fi
    if [ "$(mem_avail)" -lt "$MEM_MIN_RUN" ]; then
      echo "(only $(mem_avail) MB memory left - the simulation would stall and distort timing; stopping)"
      stop_pid "$pid"
      pkill -f mavsdk_server 2>/dev/null || true
      fail "memory exhausted during $out. Restart the simulation (./start_sim.sh) and the bridge, then rerun ./run_rerun_gt.sh (this run will be redone)."
    fi
    sleep 5
  done
  wait "$pid" 2>/dev/null || true
  pkill -f mavsdk_server 2>/dev/null || true
  sleep 2
  [ "$(rows "$out")" -ge "$N" ] || fail "$out has only $(rows "$out")/$N trials. Check Terminal 1, then rerun ./run_rerun_gt.sh (completed runs are kept)."
}

echo
echo "== gt rerun started $(date '+%Y-%m-%d %H:%M:%S'): ArUco + P, Kp $KP, seed $SEED, $N trials, controller altitude = Gazebo truth"
echo "   PX4 $(git -C "$HOME/PX4-Autopilot" describe --tags --always 2>/dev/null || echo unknown), trials.py md5 $(md5sum trials.py | cut -c1-32)"
current_wind=""
for r in "${RUNS[@]}"; do
  IFS='|' read -r name wind sigma csv base <<< "$r"
  out=$D/$name/gt_altitude
  n=$(rows "$csv")
  if [ "$n" -ge "$N" ]; then echo "== $name: $csv complete - skipped"; continue; fi
  if [ "$n" -gt 0 ]; then
    dest="$out/aborted/${csv%.csv}_partial${n}_$(date +%Y%m%d_%H%M%S).csv"
    echo "== $csv is partial ($n/$N) - moved to $dest, rerun from trial 1"
    mv "$csv" "$dest"
  fi
  if [ "$wind" != "$current_wind" ]; then
    if [ "$wind" = "0" ]; then $SYS wind.py clear
    else $SYS wind.py set --speed "$wind" --from "$WIND_FROM"; fi
    current_wind=$wind
    sleep 3
  fi
  echo "== $name: wind $wind m/s, sigma $sigma m, $N ArUco trials  $(date '+%H:%M:%S')  memory available: $(mem_avail) MB"
  run_trials "$csv" aruco --marker $MARKER --n "$N" --sigma "$sigma" --seed "$SEED" \
    --kp "$KP" --controller p --alt-source gt
  cp "$csv" "$out/"
  {
    echo "rerun of the ArUco half of $name with --alt-source gt ($(date '+%Y-%m-%d %H:%M:%S'))"
    echo "wind: $wind m/s from $WIND_FROM deg (native Gazebo wind; 0 = none), sigma: $sigma m, seed: $SEED, Kp: $KP"
    echo "baseline reused: $base"
  } > "$out/run_info.txt"
done
$SYS wind.py clear

echo "== analysis"
for r in "${RUNS[@]}"; do
  IFS='|' read -r name wind sigma csv base <<< "$r"
  $PY analyze.py --name "${name}_gt" --baseline "$base" --aruco "$csv" --out "$D/$name/gt_altitude" \
    --labels "PX4 Land (GPS)" "ArUco + P (true alt.)"
done
"$PY" -W ignore - "$L" "$D" <<'EOF'
import sys, pandas as pd
from scipy.stats import mannwhitneyu
L, D = sys.argv[1], sys.argv[2]
pairs = [("exp1_gps_error", "results_aruco.csv", "results_aruco_gt_exp1.csv"),
         ("exp2_wind", "results_aruco_wind.csv", "results_aruco_gt_exp2.csv"),
         ("exp3_combined", "results_aruco_combined.csv", "results_aruco_gt_exp3.csv")]
rows = []
for name, old, new in pairs:
    o = pd.read_csv(f"{L}/{old}"); n = pd.read_csv(f"{L}/{new}")
    for lab, d in (("original (PX4 altitude)", o), ("rerun (true altitude)", n)):
        rows.append({"experiment": name, "run": lab, "trials": len(d), "mean_error_m": d.error_m.mean(),
                     "std_error_m": d.error_m.std(), "median_error_m": d.error_m.median(), "max_error_m": d.error_m.max(),
                     "mean_dx_east_m": d.dx_east_m.mean(), "upwind_pct": 100 * (d.dx_east_m < 0).mean(),
                     "mean_time_s": d.time_s.mean(), "fallbacks": int(d.fallback.sum()),
                     "p_original_vs_rerun": "" if lab.startswith("orig") else f"{mannwhitneyu(o.error_m, n.error_m).pvalue:.4g}"})
s = pd.DataFrame(rows).round(4)
s.to_csv(f"{D}/gt_rerun_comparison.csv", index=False)
pd.set_option("display.width", 220)
print(s.to_string(index=False))
EOF
echo "== done: gt_altitude folders + $D/gt_rerun_comparison.csv"
