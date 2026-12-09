# Initial engineering audit

Audit of the repository as found, before the changes in this branch.

| | |
|---|---|
| Repository | `adebowalep/pid-vehicle-trajectory-tracking` (private) |
| HEAD audited | `7043101` (merge of PR #14, "Stop tracking generated starter files") |
| Branch of this work | `final-pid-validation-and-portfolio` |
| Audit date | 2026-12-09 |

## What existed

| Area | State at `7043101` |
|---|---|
| PID class | `PID::Init/Reset/UpdateError/TotalError/UpdateDeltaTime` in `project/pid_controller/pid_controller.*`. Conditional-integration anti-windup, no derivative on the first sample, intervals that are zero, negative, non-finite or longer than 1 s are not integrated or differentiated. |
| Steering | Heading-error PID in `main.cpp`; aim point chosen by `control::select_heading_target` (`control_utils.h`). |
| Speed | Speed PID, output split into throttle or brake by `control::map_longitudinal`; a 0.5 brake holds the car at a zero target. |
| Simulator link | Python client `simulatorAPI.py`, JSON over WebSocket to the C++ server. Opt-in `REFERENCE_CLOCK=sim`. |
| Experiments | 18 runs archived under `project/runs/` (telemetry CSV, run config, logs, plots). run03 and run12 logged nothing and are documented as invalid. |
| Evidence | Stationary-stage screenshot, run17 and run18 driving screenshots, `project/runs/run18/tracking.mp4` (70 s screen recording of a real CARLA run). |
| Tests | `project/tests/test_control.cpp` (about 100 assertions in 43 blocks after this work; about 40 before it) run by `run_tests.sh`. |
| CI | `.github/workflows/manual.yml`, the starter's Jira workflow. It failed on every pull request. |
| Docs | `README.md`, `REPORT.md` (rubric checklist in section 10). |

## Verified before changing anything

* The telemetry CSVs of runs 01-18 (the runs that existed at the start) load, and the figures quoted in `REPORT.md` section 4 can be
  recomputed from them (heading RMSE, speed RMSE, overshoot, stuck samples).
* Unit tests compile and pass with Apple clang 21 locally and with g++ 9.4 on the VM.
* `run18/tracking.mp4` decodes: 70.0 s, 1280x1280, 10 fps, h264. Frames show a car driving in CARLA.

## Defects and weaknesses found

| # | Finding | Severity | Action in this branch |
|---|---|---|---|
| 1 | `manual.yml` fails on every PR: `JIRA_BASE_URL` is not set (run `48266861261`: "Please specify JIRA_BASE_URL env"). It also uses `pull_request_target` and unpinned `@master` actions. It is a course-starter artefact and has no role in a C++ PID project. | CI | Removed. New `ci.yml`. |
| 2 | The controller's WebSocket server listened on `0.0.0.0:4567`, reachable from other machines on the network. Only the local client needs it. | Security | Binds to `127.0.0.1` by default; `CONTROLLER_BIND` overrides. |
| 3 | `yaw`, `velocity`, `time` and the other scalar inputs were not checked for NaN/infinity before reaching the planner. Arrays were checked, scalars were not. | Reliability | Safe stop on any non-finite scalar. |
| 4 | The logged `cross_track_error` is NaN in 99 % of samples (1-6 values per run). Cross-track RMSE therefore **cannot** be computed from the archived runs, and no earlier document says so. | Evidence gap | Documented; no metric invented. |
| 5 | The control period is long: median 0.56 s (1.8 Hz) of simulation time, with 1.7 s gaps. This limits usable gains and is not stated in the report. | Limitation | Measured and documented. |
| 6 | The speed overshoot at every restart from standstill follows a ~1.7 s simulation-time gap during which the last throttle command stays applied. Gains change its size but not its cause. | Controller/simulator interaction | Quantified; mitigation proposed, not implemented. |
| 7 | run01 (frame clock) stalled for 94 samples near x = 181 m; the cause was never found. | Open | Controlled repeat on the VM (see CONTROLLER_EVALUATION.md). |
| 8 | Test gaps: no tests of the gap-restart behaviour, mirrored anti-windup, wrap at the +/-pi seam, curved paths, a car facing west, duplicate points, pedal exclusivity over a sweep, or closed-loop behaviour. | Tests | Added; each new PID test was checked by mutation (see "Mutation check" below). |
| 9 | `run_tests.sh` had no warnings-as-errors or sanitizer mode. | Tests | `WERROR=1`, `SANITIZE=1`. |
| 10 | The starter client `simulatorAPI.py` compares strings with `is` (`is 'Green'`, `is not 'none'`, around lines 203 and 479). It works only through CPython's string interning and warns on newer Python. | Latent bug | Found, **deliberately left unchanged**: it is Udacity's file, outside the PID work, and the behaviour is correct on the VM's interpreter. Worth fixing to `==` if the file is ever maintained. |

## What was checked and found sound

* PID equation and sign convention: `u = Kp e + Ki integral(e dt) + Kd de/dt`, error = desired - actual,
  no stray minus sign.
* The first sample has no derivative; a zero interval keeps the older sample so the next derivative
  spans the whole change; after a gap longer than 1 s the derivative restarts and the integral
  is kept but not extended.
* Output is clamped to the limits; limits passed in the wrong order are swapped, not inverted.
* Non-finite errors never reach the integral.
* The pedal mapping can never apply throttle and brake together (tested over a sweep of commands,
  and `both_pedals_samples` is 0 in all valid runs).
* JSON parsing is wrapped in `try/catch`, missing fields produce a safe stop (brake 1) instead of a
  crash, and trajectory arrays are validated for emptiness, equal length and finiteness.
* Disconnect and reconnect reset both PIDs.

## Mutation check

Each of these bugs was inserted into `pid_controller.cpp` one at a time and the tests were rerun; all eight make
the tests fail (8 of 8 caught): conditional anti-windup removed, integral accumulated without the time step,
derivative sign flipped, long-gap detection disabled, non-finite error accepted, output clamp removed, `Reset()`
keeping the integral, and a zero interval overwriting the stored sample. The unmodified file passes. This shows the
tests are sensitive to these faults; it does not prove coverage of every fault.

## Not verifiable here

* The Udacity classroom rubric itself (login required). See `RUBRIC_COMPLIANCE.md`.
* Collisions and parked cars: no collision log was recorded in any run.
* Behaviour on a route other than the single spawn-1 route, or at a speed target other than the
  planner's 3 m/s.
