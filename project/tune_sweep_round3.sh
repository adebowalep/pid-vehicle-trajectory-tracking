#!/bin/bash
# Round 3: candidate final gains and a repeat. run03 and run12 logged nothing (black
# simulator window), so the CARLA warm-up delay was raised from 20 s to 40 s.
cd "$(dirname "$0")" || exit 1
export REFERENCE_CLOCK=sim
run() {
  local id="$1"; shift
  [ -e "runs/$id" ] && { echo "skip $id (exists)"; return; }
  echo "=== $id: $*" | tee -a runs/sweep_log.txt
  env "$@" ./vm_experiment.sh "$id" 90
}
run run14 STEER_KP=0.7 SPEED_KP=0.15
run run15 STEER_KP=1.0
run run16 STEER_KP=0.7 SPEED_KP=0.15       # repeat of run14
python3 summarize_runs.py runs/run* | tee runs/summary_round3.md
echo "SWEEP DONE"
