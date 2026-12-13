#!/usr/bin/env bash
# Experiment 3: wind + GPS error (sigma 1.5 m, same seed as Experiment 1).
# See run_wind_experiment.sh for settings.
exec bash "$(dirname "$0")/run_wind_experiment.sh" exp3_combined 1.5 combined
