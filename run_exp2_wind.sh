#!/usr/bin/env bash
# Experiment 2: wind only (no GPS error). See run_wind_experiment.sh for settings.
exec bash "$(dirname "$0")/run_wind_experiment.sh" exp2_wind 0 wind
