#!/usr/bin/env bash
# Hover-bias test (steady state): at each wind level and controller the drone holds 8 m for
# HOVER s under vision control, the true offset from the marker is recorded over the second
# half, then it lands. Terminal 3, simulation + bridge running. ~35 min with the defaults.
#   KI=0.1 ./run_hover.sh                    # winds 5 10, controllers p pi p_tc, 3 trials, 60 s
# Output: $OUTPUT/exp4_wind_controller/hover/ (summary.csv, exp4_hover_bias.png)
HOVER=${HOVER:-60} exec bash "$(dirname "$0")/run_exp4.sh"
