# Control and Trajectory Tracking for an Autonomous Vehicle

A C++ PID controller that makes a CARLA vehicle follow the trajectory produced by a
path planner. One PID controls **steering** (heading error) and one controls **speed**
(throttle and brake). Results and analysis are in [REPORT.md](REPORT.md).

Based on [udacity/nd013-c6-control-starter](https://github.com/udacity/nd013-c6-control-starter).

## Run it (Udacity VM, Ubuntu 20.04)

**Terminal 1: start CARLA** and leave it running. Restart it between runs.

```bash
/opt/carla-simulator/CarlaUE4.sh
```

**Terminal 2: one-time setup**, from the repository's `project/` folder.

```bash
./install-ubuntu.sh
```

```bash
sudo apt-get install -y libgoogle-glog-dev libgtest-dev
```

```bash
pip3 install pandas matplotlib websocket-client pygame numpy
```

Install only what is missing: the VM already has most of these.

**Test the controller logic** (needs only g++):

```bash
./tests/run_tests.sh
```

**Build.** `make clean` removes old object files shipped with the starter.

```bash
cd pid_controller && cmake . && make clean && make && cd ..
```

**Step 1, stationary vehicle** (take the screenshot now; the car must not move):

```bash
./run_main_pid.sh --stationary
```

**Normal run** (Ctrl+C to stop):

```bash
./run_main_pid.sh
```

**Tuning run**: fixed length, logs and plots archived in `runs/<id>/`.

```bash
STEER_KP=0.3 STEER_KI=0 STEER_KD=0 ./run_experiment.sh run01 90
```

**Plot** the latest run, or compare archived runs:

```bash
python3 plot_pid.py --save results/final
```

```bash
python3 plot_pid.py --compare runs/run01 runs/run02 --save results/compare
```

### Settings (environment variables)

| Variable | Default | Meaning |
|---|---|---|
| `STEER_KP`, `STEER_KI`, `STEER_KD` | 0.70, 0.002, 0.05 | steering gains |
| `SPEED_KP`, `SPEED_KI`, `SPEED_KD` | 0.15, 0.05, 0.0 | speed gains |
| `LOOKAHEAD` | 3.0 | minimum distance to the steering aim point (m) |
| `REFERENCE_CLOCK` | unset | `sim`: move the reference path by elapsed simulation time |

The default gains were selected from 14 valid fixed-length CARLA runs (see REPORT.md
section 4). They are the best found on one route and 90 s run length, not a proven optimum.

## Files

| File | Purpose |
|---|---|
| `project/pid_controller/pid_controller.h`, `.cpp` | PID class |
| `project/pid_controller/control_utils.h` | angle wrapping, aim point, pedal mapping, cross-track error |
| `project/pid_controller/main.cpp` | server: telemetry in, planner, two PIDs, commands out, logs |
| `project/pid_controller/*planner*`, `*spiral*`, `cost_functions*` | planner from the previous project |
| `project/simulatorAPI.py` | CARLA client: sends telemetry, applies commands |
| `project/run_main_pid.sh` | starts controller and client |
| `project/run_experiment.sh` | one archived tuning run |
| `project/plot_pid.py` | plots and metrics |
| `project/tests/` | tests that run without CARLA |
| `project/install-ubuntu.sh` | installs uWebSockets and libraries |

Logs written in `project/` and truncated at each controller start:

* `steer_pid_data.txt`: iteration, heading error, steering output
* `throttle_pid_data.txt`: iteration, speed error, brake, throttle
* `pid_telemetry.csv`: time, speeds, headings, P/I/D terms, position, cross-track error
* `pid_run_config.txt`: the gains actually used

The classroom text calls the logs `thottle_data.txt` and `steer_data.txt`; the code
uses the starter's real names above.

## How it works

```
CARLA -> simulatorAPI.py --websocket :4567--> main.cpp
  (path points, speeds, position, yaw, velocity, time)
main.cpp: path_planner() -> steering PID, speed PID
main.cpp --(steer, throttle, brake, new path)--> simulatorAPI.py -> CARLA
```

**PID.** `u = Kp*e + Ki*integral(e dt) + Kd*de/dt`, clamped to the output limits.
The error is always *desired minus actual*, so no minus sign is needed.

* The first sample has no derivative, which avoids a start-up spike.
* Zero, negative, non-finite or over 1 s intervals are not integrated or differentiated.
* Anti-windup: the integral stops growing while the output is past a limit in that direction.
* `dt` comes from the simulator time stamp. The starter used `time()`, which only
  resolves whole seconds.

**Speed.** `error = v_points.back() - velocity` (m/s). Output in [-1, 1]: positive is
throttle, negative is brake, never both. At a zero target and near standstill the
brake holds the car.

**Steering.** `error = wrap(desired_heading - vehicle_yaw)` (rad). The desired heading
points from the car to the first path point ahead of it and at least `LOOKAHEAD` away.
Positions are CARLA world coordinates. CARLA's y axis points right, so a positive error
means "turn right", the same sign as CARLA's steer. Output is in [-1.2, 1.2]; the client
clamps it to CARLA's [-1, 1].

This is a heading error, not a wheel angle: the PID turns it into a steer command.

## Changes to the supplied client

* Sends `vehicle_yaw`, the car's measured heading. The existing `yaw` field is the
  heading of the planned path, which cannot be used as feedback. The planner still
  receives `yaw` unchanged.
* Clamps steer, throttle and brake to CARLA's valid ranges.
* Optional `REFERENCE_CLOCK=sim`. By default the reference path advances 0.05 s of
  travel every rendered frame, so above 20 frames/s it runs ahead of the car.

In `main.cpp` there is also one guard in `path_planner()` against reading index -1
when no spiral is selected.

## Troubleshooting

* **Port 4567 or "Address already in use":** find the process with `ps aux | grep pid_controller`
  and stop only that one.
* **Desktop freezes but the terminal runs:** close the DCV desktop tab and reopen it.
* **Old cars remain:** restart CARLA.
