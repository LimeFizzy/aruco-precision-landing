#!/usr/bin/env bash
# PI gain tuning before Experiment 4. Terminal 3, with the simulation and the bridge
# running. ~15 min with the defaults.
#   ./tune_ki.sh                       # wind 5 m/s, Ki 0.05 0.1 0.2, 5 trials each
#   WIND=10 KIS="0.1 0.2" ./tune_ki.sh
# Pick the Ki with low error, no oscillation (time close to P) and no fallbacks,
# then run Experiment 4 with KI=<value> ./run_exp4.sh
set -euo pipefail
WIND=${WIND:-5}
KIS=${KIS:-0.05 0.1 0.2}
N=${N:-5}
KP=${KP:-0.4}
L=$(cd "$(dirname "$0")" && pwd)
D=${OUTPUT:-$L/output}/exp4_wind_controller/ki_tuning
PY=$L/venv/bin/python
SYS=/usr/bin/python3
cd "$L"

fail() { echo "STOP: $*" >&2; exit 1; }
pgrep -f "px4_sitl_default/bin/px4" >/dev/null || fail "PX4 simulation not running"
pgrep -f "vision_bridge.py" >/dev/null || fail "vision_bridge.py not running"
pgrep -f "trials.py|mavsdk_server" >/dev/null && fail "trials.py / mavsdk_server still running"
mkdir -p "$D"
trap '$SYS wind.py clear || true' EXIT

$SYS wind.py set --speed "$WIND" --from 270
for K in $KIS; do
  f="tune_ki_w${WIND}_ki${K}.csv"
  if [ -e "$f" ]; then echo "== $f exists - skipped (move it away to redo)"; continue; fi
  echo "== Ki $K, wind $WIND m/s, $N trials"
  timeout 900 "$PY" trials.py aruco --marker 0.0 0.0 --n "$N" --sigma 0 --kp "$KP" \
    --controller pi --ki "$K" --out "$f" || echo "(trials.py ended with an error - see above)"
  pkill -f mavsdk_server 2>/dev/null || true
  cp "$f" "$D/" 2>/dev/null || true
done
$SYS wind.py clear

echo "== summary (P with Kp $KP at the same wind is the reference)"
"$PY" -W ignore - "$WIND" $KIS <<'EOF'
import sys, os
import pandas as pd
wind, kis = sys.argv[1], sys.argv[2:]
print(f"{'Ki':>6} {'n':>3} {'error mean':>11} {'east mean':>10} {'time mean':>10} {'time max':>9} {'fallbacks':>9}")
for k in kis:
    f = f"tune_ki_w{wind}_ki{k}.csv"
    if not os.path.exists(f):
        continue
    d = pd.read_csv(f)
    print(f"{k:>6} {len(d):>3} {d.error_m.mean():>10.3f}m {d.dx_east_m.mean():>9.3f}m "
          f"{d.time_s.mean():>9.1f}s {d.time_s.max():>8.1f}s {int(d.fallback.sum()):>9}")
EOF
