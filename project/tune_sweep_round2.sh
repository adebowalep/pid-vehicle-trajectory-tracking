#!/bin/bash
# Round 2 (after round 1 showed STEER_KP=0.5 lowers heading error and that run03 logged no data).
# Usage: ./tune_sweep_round2.sh   (about 3 minutes per run)
cd "$(dirname "$0")" || exit 1
export REFERENCE_CLOCK=sim
run() {
  local id="$1"; shift
  [ -e "runs/$id" ] && { echo "skip $id (exists)"; return; }
  echo "=== $id: $*" | tee -a runs/sweep_log.txt
  env "$@" ./vm_experiment.sh "$id" 90
}
run run08 SPEED_KI=0.0                       # repeat of invalid run03
run run09 STEER_KP=0.7
run run10 STEER_KP=0.5 STEER_KI=0.0
run run11 STEER_KP=0.5 SPEED_KP=0.15
run run12 STEER_KP=0.5 SPEED_KI=0.1
run run13 STEER_KP=0.5                       # repeat of run06 (repeatability)
python3 summarize_runs.py runs/run0* runs/run1* | tee runs/summary_round2.md
echo "SWEEP DONE"
