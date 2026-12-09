#!/bin/bash
# One tuning experiment on the Udacity VM, from a clean CARLA each time.
#   STEER_KP=0.4 ./vm_experiment.sh run03 [seconds=90]
#
# 1. stops the CARLA this script started earlier (and only that one),
# 2. starts a fresh CARLA and waits until it accepts connections,
# 3. runs ./run_experiment.sh (logs, plots archived in runs/<id>/),
# 4. takes a screenshot of the VM screen in the middle of the run.
# Any STEER_*/SPEED_*/LOOKAHEAD/REFERENCE_CLOCK settings are passed through.
set -u
cd "$(dirname "$0")" || exit 1

run_id="${1:?usage: ./vm_experiment.sh <run_id> [seconds]}"
seconds="${2:-90}"
carla_sh=/opt/carla-simulator/CarlaUE4.sh
pidfile="$HOME/.vm_experiment_carla.pid"

if [ -e "runs/$run_id" ]; then
  echo "runs/$run_id already exists; choose a new run id." >&2
  exit 1
fi

# 1. Stop only the CARLA this script started (children first, then the launcher).
if [ -f "$pidfile" ]; then
  old="$(cat "$pidfile")"
  pkill -P "$old" 2>/dev/null
  kill "$old" 2>/dev/null
  rm -f "$pidfile"
  sleep 5
fi

# 2. Start CARLA and wait until port 2000 is open (at most 3 minutes).
setsid nohup "$carla_sh" > "$HOME/carla.log" 2>&1 &
echo $! > "$pidfile"
echo "Waiting for CARLA..."
for _ in $(seq 1 90); do
  ss -ltn 2>/dev/null | grep -q ':2000 ' && break
  sleep 2
done
sleep 40   # let the town finish loading

# 3 + 4. Run the experiment; screenshot halfway through (the client needs
# about 25 s to spawn the car, so the picture is taken after that).
shot="$HOME/shot_$run_id.png"
( sleep $((seconds / 2 + 15)); gnome-screenshot -f "$shot" ) &
shot_pid=$!
./run_experiment.sh "$run_id" "$seconds"
wait "$shot_pid"   # only the screenshot job; CARLA keeps running
[ -f "$shot" ] && mv "$shot" "runs/$run_id/screenshot.png"
echo "Done: runs/$run_id"
