#!/usr/bin/env bash
# Terminal 1: PX4 SITL + Gazebo with the ArUco world. Wait for the "pxh>" prompt.
# Stops leftovers from an earlier session first.
# Runs Gazebo without its GUI by default: the GUI's memory use grows for as long as it runs
# (5.3 GB in 32 min) and stalls the simulation. The bridge reads the camera itself.
#   ./start_sim.sh          # headless (recommended for runs)
#   GUI=1 ./start_sim.sh    # with the Gazebo window, e.g. to watch a few trials
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -f mavsdk_server 2>/dev/null
rm -f "$(dirname "$0")/wind_state.json"   # a new simulation starts without wind
sleep 1
free -m | awk 'NR==2 {printf "memory available before start: %d MB of %d MB\n", $7, $2}'
cd "$PX4_DIR" || exit 1
if [ "${GUI:-0}" = "1" ]; then
  unset HEADLESS
  echo "starting WITH the Gazebo GUI (watch memory: free -m)"
else
  export HEADLESS=1
  echo "starting headless (no Gazebo window); GUI=1 to show it"
fi
PX4_GZ_WORLD=aruco exec make px4_sitl gz_x500_mono_cam_down
