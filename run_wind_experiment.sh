#!/usr/bin/env bash
# Runs one wind experiment: baseline + ArUco (N trials each) under steady wind,
# then analyze.py. Output goes to $OUTPUT/<name> (default ./output/<name>).
# Called by run_exp2_wind.sh and run_exp3_combined.sh:
#   ./run_wind_experiment.sh <name> <sigma> <file suffix>
# Needs: simulation (Terminal 1) and vision_bridge.py (Terminal 2) running, no trials.py.
# Run it in Terminal 3 (takes ~35-40 min). Settings can be overridden from the environment:
#   WIND_SPEED=5 WIND_FROM=270 N=20 KP=0.4 SEED=42 ./run_exp2_wind.sh
set -euo pipefail

NAME=$1
SIGMA=$2
SUFFIX=$3
WIND_SPEED=${WIND_SPEED:-5}
WIND_FROM=${WIND_FROM:-270}
N=${N:-20}
KP=${KP:-0.4}
SEED=${SEED:-42}
MARKER="0.0 0.0"

L=$(cd "$(dirname "$0")" && pwd)
OUT=${OUTPUT:-$L/output}/$NAME
PY=$L/venv/bin/python   # venv: trials.py, analyze.py (MAVSDK)
SYS=/usr/bin/python3    # system python: wind.py (Gazebo bindings)
BASE=results_baseline_$SUFFIX.csv
ARUCO=results_aruco_$SUFFIX.csv
cd "$L"

# ---- checks before anything is changed ----
fail() { echo "STOP: $*" >&2; exit 1; }
rows() { if [ -f "$1" ]; then echo $(( $(wc -l < "$1") - 1 )); else echo 0; fi; }
pgrep -f "px4_sitl_default/bin/px4" >/dev/null || fail "PX4 simulation not running (Terminal 1)"
pgrep -f "gz sim" >/dev/null || fail "Gazebo not running (Terminal 1)"
pgrep -f "vision_bridge.py" >/dev/null || fail "vision_bridge.py not running (Terminal 2)"
pgrep -f "trials.py|wind_check.py|mavsdk_server" >/dev/null && \
  fail "trials.py / wind_check.py / mavsdk_server still running (pkill -f mavsdk_server; pkill -f trials.py)"
[ -f calib.json ] || fail "calib.json missing (run trials.py calibrate)"
for f in "$BASE" "$ARUCO"; do
  # a complete CSV (N trials) is kept and skipped, so a stopped run can be resumed
  n=$(rows "$L/$f")
  [ "$n" -gt 0 ] && [ "$n" -lt "$N" ] && fail "$L/$f is partial ($n/$N trials) - move it away first."
  [ -e "$OUT/$f" ] && fail "$OUT/$f exists - this experiment was already run."
done
mkdir -p "$OUT"

exec > >(tee -a "$OUT/run_log.txt") 2>&1
trap '$SYS wind.py clear || echo "WARNING: could not clear the wind"' EXIT

# trials.py writes every trial but often hangs on exit (MAVSDK/gRPC shutdown), both
# after "Done." and after a crash. Wait for the CSV to hold N trials, then stop it and
# its mavsdk_server. If no new trial appears for STALL seconds, stop it and fail.
STALL=${STALL:-420}
stop_pid() {
  pkill -TERM -P "$1" 2>/dev/null || true
  kill -TERM "$1" 2>/dev/null || true
  sleep 3
  pkill -KILL -P "$1" 2>/dev/null || true
  kill -KILL "$1" 2>/dev/null || true
}
run_trials() {  # <csv> <trials.py args...>
  local out=$1; shift
  if [ "$(rows "$out")" -ge "$N" ]; then
    echo "== $out already has $N trials - skipped"
    return
  fi
  $PY trials.py "$@" --out "$out" &
  local pid=$! last=-1 since=$SECONDS r
  while kill -0 "$pid" 2>/dev/null; do
    r=$(rows "$out")
    if [ "$r" -ge "$N" ]; then
      sleep 20  # time to print Done and exit normally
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
    sleep 5
  done
  wait "$pid" 2>/dev/null || true
  pkill -f mavsdk_server 2>/dev/null || true
  sleep 2
  [ "$(rows "$out")" -ge "$N" ] || fail "$out has only $(rows "$out")/$N trials - trials.py stopped early. Check Terminal 1, move the partial CSV away, rerun."
}

echo "== $NAME  $(date '+%Y-%m-%d %H:%M:%S')"
$SYS wind.py set --speed "$WIND_SPEED" --from "$WIND_FROM"
{
  if [ -s "$OUT/run_info.txt" ]; then echo; echo "resumed: $(date '+%Y-%m-%d %H:%M:%S')"
  else echo "experiment: $NAME"; echo "started: $(date '+%Y-%m-%d %H:%M:%S')"; fi
  echo "trials per method: $N, GPS error sigma: $SIGMA m, seed: $SEED, Kp: $KP, marker: $MARKER"
  echo "wind (Gazebo WindEffects + motor-model rotor drag, see wind.py):"
  cat wind_state.json
  echo
  echo "PX4: $(git -C "$HOME/PX4-Autopilot" describe --tags --always 2>/dev/null || echo unknown)"
} >> "$OUT/run_info.txt"

echo "== baseline ($N trials)"
run_trials "$BASE" baseline --marker $MARKER --n "$N" --sigma "$SIGMA" --seed "$SEED"
echo "== ArUco + P ($N trials)"
run_trials "$ARUCO" aruco --marker $MARKER --n "$N" --sigma "$SIGMA" --seed "$SEED" --kp "$KP"

$SYS wind.py clear
echo "finished: $(date '+%Y-%m-%d %H:%M:%S')" >> "$OUT/run_info.txt"

echo "== analysis"
$PY analyze.py --name "$NAME" --baseline "$BASE" --aruco "$ARUCO" --out "$OUT"
cp "$BASE" "$ARUCO" "$OUT/"
echo "== done: $OUT"
