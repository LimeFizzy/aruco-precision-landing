#!/usr/bin/env bash
# Experiment 4: wind level x controller grid. Run in Terminal 3 with the simulation
# (start_sim.sh) and the bridge (start_bridge.sh) running.
#   KI=0.1 ./run_exp4.sh                    # KI from tune_ki.sh is required for pi cells
# Settings (environment):
#   WINDS="0 5 10"  CONTROLLERS="p pi p_tc pi_tc"
#   N=20 SIGMA=0 KP=0.4 KI=<tuned> SEED=42 WIND_FROM=270 STALL=420
# Every cell has its own CSV (results_exp4_w<wind>_<controller>.csv). Complete cells are
# skipped, so after a crash just start it again; a partial cell is moved to aborted/ and
# rerun from trial 1. ~13 min per cell.
# Hover mode (run_hover.sh): HOVER=60 -> every trial first holds 8 m for 60 s under vision
# control (steady-state bias test), CSVs results_hover_w<wind>_<controller>.csv, output in
# exp4_wind_controller/hover/, defaults WINDS="5 10" CONTROLLERS="p pi p_tc" N=3.
set -euo pipefail

HOVER=${HOVER:-0}
if [ "$HOVER" != "0" ]; then
  WINDS=${WINDS:-5 10}; N=${N:-3}; PREFIX=results_hover
  CONTROLLERS=${CONTROLLERS:-p pi p_tc}
else
  WINDS=${WINDS:-0 5 10}; N=${N:-20}; PREFIX=results_exp4
  CONTROLLERS=${CONTROLLERS:-p pi p_tc pi_tc}
fi
ALT_SOURCE=${ALT_SOURCE:-gt}  # altitude for the ArUco controller: gt (ideal rangefinder) or px4
SIGMA=${SIGMA:-0}
KP=${KP:-0.4}
KI=${KI:-}
SEED=${SEED:-42}
WIND_FROM=${WIND_FROM:-270}
STALL=${STALL:-420}
MARKER="0.0 0.0"

L=$(cd "$(dirname "$0")" && pwd)
OUT=${OUTPUT:-$L/output}/exp4_wind_controller
[ "$HOVER" != "0" ] && OUT=$OUT/hover
PY=$L/venv/bin/python
SYS=/usr/bin/python3
cd "$L"

fail() { echo "STOP: $*" >&2; exit 1; }
rows() { if [ -f "$1" ]; then echo $(( $(wc -l < "$1") - 1 )); else echo 0; fi; }
mem_avail() { awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo; }  # MB
MEM_MIN_START=${MEM_MIN_START:-1500}
MEM_MIN_RUN=${MEM_MIN_RUN:-300}
# The Gazebo server leaks ~70-75 MB/min (headless, 2026-10-24), ~0.9 GB per 12-min cell: only
# start a cell with enough room for all of it, so the run stops between cells, not inside one.
MEM_MIN_CELL=${MEM_MIN_CELL:-1500}
csv_name() { echo "${PREFIX}_w${1}_${2}.csv"; }

# ---- checks before anything is changed ----
pgrep -f "px4_sitl_default/bin/px4" >/dev/null || fail "PX4 simulation not running (Terminal 1: ./start_sim.sh)"
pgrep -f "gz sim" >/dev/null || fail "Gazebo not running (Terminal 1)"
pgrep -f "vision_bridge.py" >/dev/null || fail "vision_bridge.py not running (Terminal 2: ./start_bridge.sh)"
pgrep -f "trials.py|wind_check.py|mavsdk_server" >/dev/null && \
  fail "trials.py / wind_check.py / mavsdk_server still running (pkill -f mavsdk_server; pkill -f trials.py)"
[ -f calib.json ] || fail "calib.json missing (run trials.py calibrate)"
[ "$(mem_avail)" -ge "$MEM_MIN_START" ] || fail "only $(mem_avail) MB memory available (< $MEM_MIN_START MB). Restart the simulation: ./start_sim.sh"
case " $CONTROLLERS " in *" pi "*|*" pi_tc "*)
  [ -n "$KI" ] || fail "KI not set - run ./tune_ki.sh first, then KI=<value> ./run_exp4.sh";;
esac
mkdir -p "$OUT/aborted"

exec > >(tee -a "$OUT/run_log.txt") 2>&1
trap '$SYS wind.py clear || echo "WARNING: could not clear the wind"' EXIT

# guards against MAVSDK hangs at exit and stalled runs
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
      fail "memory exhausted during $out. Restart the simulation (./start_sim.sh) and the bridge, then rerun (this cell will be redone)."
    fi
    sleep 5
  done
  wait "$pid" 2>/dev/null || true
  pkill -f mavsdk_server 2>/dev/null || true
  sleep 2
  [ "$(rows "$out")" -ge "$N" ] || fail "$out has only $(rows "$out")/$N trials. Check Terminal 1, then rerun ./run_exp4.sh (completed cells are kept)."
}

{
  echo
  echo "== run started $(date '+%Y-%m-%d %H:%M:%S')"
  echo "winds: $WINDS m/s from $WIND_FROM deg (Gazebo wind), controllers: $CONTROLLERS, hover: $HOVER s"
  echo "trials per cell: $N, GPS error sigma: $SIGMA m, seed: $SEED, Kp: $KP, Ki: ${KI:-n/a}, marker: $MARKER, controller altitude: $ALT_SOURCE"
  echo "PX4: $(git -C "$HOME/PX4-Autopilot" describe --tags --always 2>/dev/null || echo unknown)"
  echo "trials.py md5: $(md5sum trials.py | cut -c1-32)"
} >> "$OUT/run_info.txt"

for W in $WINDS; do
  cells=$CONTROLLERS
  todo=0
  for C in $cells; do
    f=$(csv_name "$W" "$C"); n=$(rows "$f")
    if [ "$n" -gt 0 ] && [ "$n" -lt "$N" ]; then
      dest="$OUT/aborted/${f%.csv}_partial${n}_$(date +%Y%m%d_%H%M%S).csv"
      echo "== $f is partial ($n/$N) - moved to $dest, cell will be rerun"
      mv "$f" "$dest"; n=0
    fi
    if [ "$n" -lt "$N" ]; then todo=1; fi
  done
  [ "$todo" = "1" ] || { echo "== wind $W m/s: all cells complete - skipped"; continue; }

  echo "== wind $W m/s  $(date '+%H:%M:%S')"
  if [ "$W" = "0" ]; then $SYS wind.py clear
  else $SYS wind.py set --speed "$W" --from "$WIND_FROM"; fi
  sleep 3

  for C in $cells; do
    f=$(csv_name "$W" "$C")
    if [ "$(rows "$f")" -ge "$N" ]; then echo "== $f complete - skipped"; continue; fi
    if [ "$(mem_avail)" -lt "$MEM_MIN_CELL" ]; then
      fail "only $(mem_avail) MB memory left - not enough for another cell (Gazebo leaks ~70 MB/min). Completed cells are kept. Restart the simulation (./start_sim.sh) and the bridge, then run the same command again."
    fi
    echo "== wind $W m/s, $C ($N trials)  $(date '+%H:%M:%S')  memory available: $(mem_avail) MB"
    extra="--alt-source $ALT_SOURCE"
    case "$C" in pi|pi_tc) extra="$extra --ki $KI";; esac
    [ "$HOVER" != "0" ] && extra="$extra --hover $HOVER"
    # shellcheck disable=SC2086
    run_trials "$f" aruco --marker $MARKER --n "$N" --sigma "$SIGMA" --seed "$SEED" \
      --kp "$KP" --controller "$C" $extra
    cp "$f" "$OUT/"
  done
done

$SYS wind.py clear
echo "finished: $(date '+%Y-%m-%d %H:%M:%S')" >> "$OUT/run_info.txt"
echo "== analysis"
if [ "$HOVER" != "0" ]; then
  $PY analyze_hover.py --dir "$L" --out "$OUT"
else
  $PY analyze_exp4.py --dir "$L" --out "$OUT"
fi
echo "== done: $OUT"
