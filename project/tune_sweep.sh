#!/bin/bash
# Sequential tuning sweep on the VM. Each experiment changes ONE gain versus the
# run02 baseline (default gains, sim-time reference) and is archived in runs/<id>.
# Usage: ./tune_sweep.sh   (about 2.5 minutes per run)
cd "$(dirname "$0")" || exit 1
export REFERENCE_CLOCK=sim
run() {  # run <id> "<ENV=VAL ...>"
  local id="$1"; shift
  [ -e "runs/$id" ] && { echo "skip $id (exists)"; return; }
  echo "=== $id: $*" | tee -a runs/sweep_log.txt
  env "$@" ./vm_experiment.sh "$id" 90
}
mkdir -p runs
run run03 SPEED_KI=0.0
run run04 SPEED_KI=0.02
run run05 SPEED_KP=0.4 SPEED_KI=0.02
run run06 STEER_KP=0.5
run run07 STEER_KD=0.15
python3 summarize_runs.py runs/run0* | tee runs/summary.md
echo "SWEEP DONE"
