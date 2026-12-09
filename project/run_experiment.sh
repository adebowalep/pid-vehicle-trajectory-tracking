#!/bin/bash
# Run one tuning experiment and archive its logs, so the next run cannot erase them.
#   STEER_KP=0.4 SPEED_KP=0.25 ./run_experiment.sh run02 [seconds]
# The run stops after the given time (default 90 s) so runs are comparable.
# Restart CARLA between runs to remove the previous actors.
set -u
cd "$(dirname "$0")" || exit 1

run_id="${1:?usage: ./run_experiment.sh <run_id> [seconds]}"
seconds="${2:-90}"
out="runs/$run_id"
if [ -e "$out" ]; then
  echo "$out already exists; choose a new run id." >&2
  exit 1
fi

RUN_SECONDS="$seconds" ./run_main_pid.sh

mkdir -p "$out"
for log in steer_pid_data.txt throttle_pid_data.txt pid_telemetry.csv pid_run_config.txt; do
  [ -f "$log" ] && cp "$log" "$out/"
done
echo "reference_clock=${REFERENCE_CLOCK:-frame}" >> "$out/pid_run_config.txt"
echo "Saved logs to $out"
python3 plot_pid.py --run "$out" --save "$out/plots"
