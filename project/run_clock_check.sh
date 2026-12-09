#!/bin/bash
# Controlled repeat of the frame-clock vs simulation-clock comparison (REPORT run01 vs run02).
#   run19: frame clock, baseline gains   (repeat of run01)
#   run20: frame clock, selected gains
#   run21: simulation clock, selected gains (another repeat of run17/run18)
# Each run restarts CARLA (vm_experiment.sh). About 12 minutes in total.
set -u
cd "$(dirname "$0")" || exit 1
REFERENCE_CLOCK=frame STEER_KP=0.3 SPEED_KP=0.25 ./vm_experiment.sh run19 90
mkdir -p ../docs/vm_capture
python3 carla_info.py > ../docs/vm_capture/carla_info.txt 2>&1
REFERENCE_CLOCK=frame ./vm_experiment.sh run20 90
REFERENCE_CLOCK=sim ./vm_experiment.sh run21 90
echo "clock check finished"
