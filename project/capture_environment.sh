#!/bin/bash
# Record the software environment of a CARLA machine (the Udacity VM) so the
# experiments can be reproduced. Writes docs/vm_capture/*. No secrets: it only
# runs the version commands below, never `env`, and prints no host name or address.
#   ./capture_environment.sh [--build]     --build also rebuilds the controller
set -u
cd "$(dirname "$0")" || exit 1
out="../docs/vm_capture"
mkdir -p "$out"
f="$out/environment.txt"
section() { printf '\n## %s\n' "$1" >> "$f"; }
run() { printf '$ %s\n' "$*" >> "$f"; "$@" >> "$f" 2>&1; }

: > "$f"
echo "# Environment capture, $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$f"
section "git";      run git rev-parse HEAD; run git log -1 --format=%cd; run git status -s
section "os";       run uname -sr; run lsb_release -ds; run nproc; run free -h
section "gpu";      (lspci 2>/dev/null | grep -i -E 'vga|3d|display') >> "$f" 2>&1
section "compilers"; run g++ --version; run cmake --version; run make --version
section "python";   run python3 --version
python3 - >> "$f" 2>&1 <<'PY'
import importlib
for m in ["carla", "numpy", "pandas", "matplotlib", "pygame", "imageio_ffmpeg", "websockets"]:
    try:
        mod = importlib.import_module(m)
        print(m, getattr(mod, "__version__", "(no __version__)"), getattr(mod, "__file__", ""))
    except Exception as e:
        print(m, "NOT IMPORTABLE:", type(e).__name__)
PY
section "carla install"
ls /opt 2>&1 >> "$f"
ls /opt/carla-simulator 2>&1 | head -20 >> "$f"
(cat /opt/carla-simulator/VERSION 2>/dev/null; ls /opt/carla-simulator/PythonAPI/carla/dist 2>/dev/null) >> "$f"
for p in /opt/carla-simulator/CarlaUE4.sh; do echo "launcher: $p"; done >> "$f"
section "libraries"
dpkg -l 2>/dev/null | grep -E 'libuv1-dev|libssl-dev|zlib1g-dev|gnuplot|libboost-dev|python3-dev' | awk '{print $2, $3}' >> "$f"
ls /usr/local/lib 2>/dev/null | grep -i uWS >> "$f"
ls -d "$PWD"/pid_controller/eigen-3* >> "$f" 2>&1
section "simulator configuration (from the sources, not guessed)"
{ grep -n "load_world\|get_spawn_points()\[\|--host\|--port\|default='localhost'\|default=2000\|--res\|--rolename\|fixed_delta\|synchronous" simulatorAPI.py | head -30
  echo "carla launch: /opt/carla-simulator/CarlaUE4.sh (no extra flags, see vm_experiment.sh)"
  grep -n "default" simulatorAPI.py | grep -i "map\|town" ; } >> "$f" 2>&1
section "run commands"
cat >> "$f" <<'TXT'
build:     cd project/pid_controller && cmake . && make
unit test: cd project && ./tests/run_tests.sh
one run:   cd project && REFERENCE_CLOCK=sim ./vm_experiment.sh <run_id> 90
recording: cd project && REFERENCE_CLOCK=sim ./record_run.sh <run_id>
TXT

# Preserve the logs that exist on the VM (capped, so nothing large is committed).
mkdir -p "$out/logs"
for l in "$HOME"/run18.log "$HOME"/sweep*.log; do
  [ -f "$l" ] && tail -n 300 "$l" > "$out/logs/$(basename "$l")"
done
[ -f "$HOME/carla.log" ] && tail -n 200 "$HOME/carla.log" > "$out/logs/carla_tail.log"

if [ "${1:-}" = "--build" ]; then
  ( cd pid_controller && cmake . > "../$out/logs/cmake.log" 2>&1 && make > "../$out/logs/build.log" 2>&1; echo "build exit: $?" >> "../$out/logs/build.log" )
  ./tests/run_tests.sh > "$out/logs/unit_tests.log" 2>&1; echo "test exit: $?" >> "$out/logs/unit_tests.log"
fi
echo "Wrote $out/"
