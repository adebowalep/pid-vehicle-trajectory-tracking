#!/bin/bash
# Record the VM screen while one experiment runs (uses the ffmpeg binary that ships
# with the imageio-ffmpeg pip package: pip3 install --user imageio-ffmpeg).
#   REFERENCE_CLOCK=sim ./record_run.sh run18 [record_seconds]
# The video is saved as runs/<id>/tracking.mp4 next to the run's logs.
cd "$(dirname "$0")" || exit 1
run_id="${1:?usage: ./record_run.sh <run_id> [record_seconds]}"
secs="${2:-70}"
ff="$(python3 -c 'import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())')" || exit 1
size="$(xrandr --current 2>/dev/null | awk '/\*/ {print $1; exit}')"
size="${size%%_*}"   # xrandr prints e.g. 1232x1232_59.95-445_dcv
size="${size:-1280x1024}"
echo "ffmpeg: $ff  screen: $size  display: ${DISPLAY:-:0}"

./vm_experiment.sh "$run_id" 90 &
exp_pid=$!
# Start recording when the simulator client window exists.
for _ in $(seq 1 120); do pgrep -f simulatorAPI.py >/dev/null && break; sleep 1; done
sleep 3
"$ff" -loglevel error -y -f x11grab -framerate 10 -video_size "$size" -i "${DISPLAY:-:0}" \
  -t "$secs" -vf scale=1280:-2 -c:v libx264 -preset veryfast -crf 28 -pix_fmt yuv420p \
  "$HOME/tracking_$run_id.mp4"
wait "$exp_pid"
[ -f "$HOME/tracking_$run_id.mp4" ] && mv "$HOME/tracking_$run_id.mp4" "runs/$run_id/tracking.mp4"
ls -la "runs/$run_id/tracking.mp4"
