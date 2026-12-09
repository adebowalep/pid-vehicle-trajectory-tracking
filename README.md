# PID Vehicle Trajectory Tracking in CARLA

![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![CARLA](https://img.shields.io/badge/CARLA-Simulator-2E7D32?style=for-the-badge)
![PID](https://img.shields.io/badge/Control-PID-blue?style=for-the-badge)
![CMake](https://img.shields.io/badge/CMake-064F8C?style=for-the-badge&logo=cmake&logoColor=white)
[![CI](https://github.com/adebowalep/pid-vehicle-trajectory-tracking/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/adebowalep/pid-vehicle-trajectory-tracking/actions/workflows/ci.yml)

Two PID controllers, written in C++, make a simulated car follow a planned path in the
[CARLA](https://carla.org) driving simulator: one steers (from heading error), the other holds speed
(throttle and brake). The controllers were tuned in 22 recorded simulator runs, and every number below comes
from those runs' telemetry.

## Demo: PID trajectory tracking in CARLA

[![Watch the CARLA PID demonstration](docs/assets/demo_thumbnail.png)](https://github.com/adebowalep/pid-vehicle-trajectory-tracking/blob/main/project/runs/run18/tracking.mp4)

**[Watch the full simulation (70 s, `project/runs/run18/tracking.mp4`)](https://github.com/adebowalep/pid-vehicle-trajectory-tracking/blob/main/project/runs/run18/tracking.mp4)**

A real screen recording (about 70 s) of run18 on the Udacity VM with the selected gains. It shows the CARLA window
beside the controller terminal, with the planner state ("FOLLOW LANE", "DECEL TO STOP") and the speed readout. It is
one unedited recording, not a composite. The left panel is partly cropped, the car is nearly stationary around
0:28 and 0:62 while it waits at stops, and the recording was not synchronised with the telemetry, so it
illustrates the behaviour rather than measuring it.

| Pulling away | Cruising at the 3 m/s target |
|---|---|
| ![start](docs/assets/carla_driving_start.png) | ![cruise](docs/assets/carla_driving_cruise.png) |

The repository is private. The video link opens for people who have access to it.

## Key engineering results

From `reports/controller_comparison.csv`, recomputed from the archived telemetry (90 s runs, one route in Town03).
"Baseline" is run02; "selected" is the final gains, run six times.

| | baseline (run02) | selected gains (6 runs) |
|---|---|---|
| Heading RMSE | 0.163 rad | 0.067-0.092 rad |
| Max heading error in the sharp bend | 0.61 rad | 0.27-0.48 rad |
| Speed overshoot above the 3 m/s target | 1.79 m/s | 0.00-0.53 m/s |
| Steady-state speed error (cruise) | 0.09 m/s | 0.03-0.05 m/s |
| Steering variation | 0.0085 /s | 0.009-0.014 /s |
| Throttle and brake applied together | never | never |
| Steering or pedal saturation | none | none |

What these numbers do **not** show: lateral (cross-track) error was not logged usably, so lane keeping is unmeasured;
the gains are the best of those tried, not optimal; and six repeats are not a significance test. Details in
[docs/CONTROLLER_EVALUATION.md](docs/CONTROLLER_EVALUATION.md).

## System architecture

```mermaid
flowchart LR
    CARLA["CARLA 0.9.9 server"]
    PY["simulatorAPI.py<br/>Python client"]
    SRV["main.cpp<br/>C++ server, 127.0.0.1:4567"]
    PLAN["Behavior FSM +<br/>spiral planner"]
    AIM["Aim point<br/>3 m lookahead"]
    SPID["Steering PID<br/>heading error"]
    VPID["Speed PID<br/>speed error"]
    MAP["Pedal mapping"]

    CARLA -- "pose, speed, yaw, time (feedback)" --> PY
    PY -- "JSON over WebSocket" --> SRV
    SRV --> PLAN
    PLAN -- "reference x, y, v" --> AIM --> SPID
    PLAN -- "target speed" --> VPID --> MAP
    SPID -- steer --> SRV
    MAP -- "throttle / brake" --> SRV
    SRV -- "JSON" --> PY
    PY -- "VehicleControl" --> CARLA
```

The two feedback loops, the PID internals and the evaluation pipeline are drawn in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## PID controller design

* **Steering.** The error is `wrap(desired heading - vehicle yaw)` in radians. The desired heading points from the
  car to the first path point that is ahead of it and at least 3 m away. CARLA's y axis points right, so a positive
  error means "turn right", which is also the sign of CARLA's steer: no sign flip is needed. Gains 0.70 / 0.002 / 0.05, output limit +-1.2 (the client clamps to +-1).
* **Speed.** The error is `target speed - speed` in m/s, from the planner's velocity profile. One signed output in
  [-1, 1] becomes throttle when positive and brake when negative, never both. At a zero target and standstill the
  car is held with a 0.5 brake. Gains 0.15 / 0.05 / 0.
* The client sends the car's measured heading (`vehicle_yaw`); the starter's `yaw` field is the path's heading and cannot
  be used as feedback.

## Mathematical implementation

$$u(t) = K_p\,e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt}, \qquad e = \text{desired} - \text{measured}$$

In discrete time, with the simulator's own time step $\Delta t_k = t_k - t_{k-1}$:

$$I_k = I_{k-1} + e_k\,\Delta t_k, \qquad D_k = \frac{e_k - e_{k-1}}{\Delta t_k}, \qquad u_k = \operatorname{clamp}\left(K_p e_k + K_i I_k + K_d D_k\right)$$

* No derivative on the first sample (it would be a spike). A zero interval keeps the older sample, so the next derivative spans the whole change.
* Intervals that are zero, negative, not finite, or longer than 1 s add nothing to the integral, and the derivative restarts after a long gap.
* Conditional-integration anti-windup: the integral stops growing while the output is beyond a limit and the error would push it further.
* A NaN or infinite error never reaches the integral.

Source: [`pid_controller.cpp`](project/pid_controller/pid_controller.cpp), [`control_utils.h`](project/pid_controller/control_utils.h).

## Gain tuning and experiments

Gains were found by changing one thing at a time from a baseline, 90 s per run, restarting CARLA between runs. 22 runs
are archived in [`project/runs/`](project/runs/): 20 valid and 2 invalid (the simulator window stayed black and nothing was
logged; they are kept and marked, not averaged).

* **Steering Kp** is the gain that mattered: heading RMSE fell from 0.16 rad (Kp 0.3) to 0.10 (0.5) to 0.07-0.09 (0.7). Kp 1.0 reached 0.056 but with the most steering activity, so 0.7 was kept.
* Steering **Ki and Kd** made no measurable difference.
* **Speed Ki** removes the steady-state error: 0.90 m/s with Ki = 0, 0.36 with 0.02, 0.09 with 0.05.
* **Speed Kp 0.40** overshot to 6.8 m/s and saturated the throttle; **0.15** removed the start-up overshoot.

Full tables, definitions and reasoning: [docs/CONTROLLER_EVALUATION.md](docs/CONTROLLER_EVALUATION.md) and [REPORT.md](REPORT.md).

## Evaluation

![Steering Kp sweep](project/results/evaluation/steering_kp_sweep.png)

![Speed tracking](project/results/evaluation/speed_tracking_comparison.png)

![Metrics for every valid run](project/results/evaluation/comparison_metrics.png)

More: [startup transient](project/results/evaluation/startup_transient.png), [control period](project/results/evaluation/control_period.png),
[the bend](project/results/evaluation/bend_run18.png), [PID term plots](project/results/final/).

## Testing and CI

* **Unit tests** ([`project/tests/test_control.cpp`](project/tests/test_control.cpp)): about 100 assertions in 43 blocks covering the PID
  terms, saturation, anti-windup, time-step handling, reset, NaN/infinity, angle wrapping, aim-point geometry, pedal exclusivity, and
  closed-loop behaviour on simple plants. They need only a C++14 compiler:
  `./project/tests/run_tests.sh` (add `SANITIZE=1` for AddressSanitizer and UBSan, `WERROR=1` for warnings as errors).
  Mutation check: eight deliberate bugs inserted one at a time into the PID (no anti-windup, integral without dt, flipped derivative sign, no gap detection, NaN accepted, no output clamp, reset keeping the integral, zero-interval overwrite) are each caught by the tests.
* **CI** ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs the tests with g++ and clang++, with and without sanitizers, and recomputes
  the metrics from the archived telemetry to check the committed CSV. CARLA is not installed in CI.
* **Simulator validation is separate and manual**: runs on the Udacity VM, archived under `project/runs/`.
  The closed-loop plant tests are not simulator evidence.

## Reproducibility

Environment and exact versions: [docs/ENVIRONMENT.md](docs/ENVIRONMENT.md).

```bash
# Without CARLA: tests, metrics and figures
./project/tests/run_tests.sh
cd project && python3 analyze_runs.py --rank --plots results/evaluation
python3 plot_pid.py --compare runs/run02 runs/run18 --save results/compare
```

```bash
# With CARLA (Udacity VM, Ubuntu 20.04): terminal 1
/opt/carla-simulator/CarlaUE4.sh
```

```bash
# terminal 2, from project/
./install-ubuntu.sh
(cd pid_controller && cmake . && make)
./run_main_pid.sh --stationary      # step 1: the car must not move
./run_experiment.sh run23 90        # 90 s run, logs and plots in runs/run23/
```

Gains and options are environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `STEER_KP`, `STEER_KI`, `STEER_KD` | 0.70, 0.002, 0.05 | steering gains |
| `SPEED_KP`, `SPEED_KI`, `SPEED_KD` | 0.15, 0.05, 0.0 | speed gains |
| `LOOKAHEAD` | 3.0 | minimum distance to the steering aim point (m) |
| `REFERENCE_CLOCK` | `sim` | `frame` restores the original frame-counting reference (it stalled in 3 of 3 runs on the VM) |
| `CONTROLLER_BIND` | `127.0.0.1` | address the controller listens on; keep it local |

## Repository layout

| Path | Contents |
|---|---|
| `project/pid_controller/pid_controller.{h,cpp}` | The `PID` class: `Init`, `UpdateError` (discrete integral and derivative), `TotalError`, `UpdateDeltaTime`, `Reset`. Two instances are created in `main.cpp`. |
| `project/pid_controller/main.cpp` | C++ WebSocket server: reads telemetry, runs the planner, computes the steering and speed errors, calls the PIDs, sends steer/throttle/brake, logs `pid_telemetry.csv`. |
| `project/pid_controller/control_utils.h` | Header-only helpers: angle wrapping, aim-point selection, throttle/brake mapping. Unit tested. |
| `project/pid_controller/` (other files) | Udacity's planner (behavior FSM, spiral and cost functions), `json.hpp`, bundled Eigen, `matplotlibcpp.h`. |
| `project/simulatorAPI.py` | Python client between CARLA and the controller (Udacity's, with the clock and heading-feedback changes). |
| `project/run_main_pid.sh`, `run_experiment.sh`, `vm_experiment.sh`, `record_run.sh`, `tune_sweep*.sh` | Build/run the controller, run one logged 90 s experiment, tuning sweeps, screen recording. |
| `project/analyze_runs.py`, `evaluation_plots.py`, `plot_pid.py`, `summarize_runs.py`, `check_metrics_csv.py` | Metrics, figures and comparisons from the archived telemetry (no CARLA needed). |
| `project/tests/` | Unit tests (`test_control.cpp`) and `run_tests.sh`. |
| `project/runs/` | One folder per simulator run: config, telemetry CSV, logs, plots; run18 also has `tracking.mp4`. |
| `project/results/` | Figures used in the report and README. |
| `reports/controller_comparison.csv` | Metrics for all 22 runs. |
| `REPORT.md` | The project report: plots, what each PID term does, tuning, automatic tuning, model-free against model-based control. |
| `docs/` | Architecture, environment, audit, rubric mapping, evaluation, portfolio review. |

## Engineering challenges

* **A 1 s time resolution.** The starter computed the time step with `time()`, which is 0 for most cycles. The controller now
  uses the simulator's time stamp, and treats zero, negative and over-1 s intervals explicitly.
* **Measured heading, not the path's heading.** Feedback needs the car's own yaw; the client now sends it.
* **A reference path that outran the car.** The original client advanced the reference per rendered frame; at the VM's ~55 frames/s the car cut a corner and stalled at the same place in 3 of 3 runs. It now advances by simulation time (0 stalls in the runs since).
* **Start-up overshoot is a sampling gap, not just gains.** A 1.7 s jump of the simulation clock leaves the last throttle applied; lower speed Kp shrinks the overshoot but does not remove the cause.
* **Slow control rate.** About 1.8 control updates per second of simulation time, which limits how aggressive the gains can be.

## Known limitations

* No lateral-error or collision measurement: a small heading error does not guarantee staying in the lane.
* One route, one map, one speed target, 90 s runs, one simulator build.
* Manually tuned gains: the best of those tried, not optimal. Automatic tuning is documented, not implemented.
* A curvature feed-forward and a throttle slew limit at restart are identified but not implemented.
* A research and course project: no claim of safety for a real vehicle.

## Attribution

Based on the [Udacity Self-Driving Car Engineer Nanodegree](https://github.com/udacity/nd013-c6-control-starter) control project
starter. The starter code, the planner from the previous course project and the supplied simulator client are Udacity's and are
covered by [LICENSE.txt](LICENSE.txt); original copyright notices are kept in the source files. Third-party code in the repository:
[Eigen](https://eigen.tuxfamily.org) 3.3.7 (MPL 2.0), [nlohmann/json](https://github.com/nlohmann/json) 2.1.1 (MIT) and `matplotlibcpp`.
CARLA and uWebSockets are used as external dependencies under their own licenses. The Udacity license restricts redistribution of
course material, so check it before changing the repository's visibility.
