#!/bin/bash
# Start the PID controller, then the CARLA client. CARLA must already be running.
#   ./run_main_pid.sh                normal run
#   ./run_main_pid.sh --stationary   step 1: the car must not move
# Gains can be overridden, e.g.  STEER_KP=0.4 ./run_main_pid.sh
cd "$(dirname "$0")" || exit 1

./pid_controller/pid_controller "$@" &
controller_pid=$!
# Stop only the controller started here, so port 4567 is free for the next run.
trap 'kill "$controller_pid" 2>/dev/null' EXIT

sleep 1.0
if ! kill -0 "$controller_pid" 2>/dev/null; then
  echo "The controller did not start (not built, or port 4567 already in use)." >&2
  exit 1
fi
if [ -n "${RUN_SECONDS:-}" ]; then
  # Fixed-length run, for comparable tuning experiments.
  timeout --foreground --signal=INT --kill-after=10 "$RUN_SECONDS" python3 simulatorAPI.py
else
  python3 simulatorAPI.py
fi
