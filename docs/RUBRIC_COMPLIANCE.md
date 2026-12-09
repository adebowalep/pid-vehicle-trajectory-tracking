# Udacity rubric compliance

**Source of the criteria.** The authoritative rubric is in the Udacity classroom and needs a login,
which I do not have; the starter README only says to check it (Step 8). The criteria below are the
ones listed in `REPORT.md` section 10, which were compiled from the project instructions supplied
with the starter. If the classroom rubric has a criterion that is not listed here, it is not covered
by this document.

Each row was re-checked against the code and the archived evidence on 2026-12-09.

| # | Criterion | Implementation | Evidence | Status |
|---|---|---|---|---|
| 1 | Builds and runs from the Linux command line | `project/pid_controller/CMakeLists.txt`, `README.md` | `docs/vm_capture/logs/build.log` ("Built target pid_controller", exit 0), `cmake.log` | Met, on the VM |
| 2 | README and code comments | `README.md`, header comments in `pid_controller.h`, `control_utils.h`, `main.cpp` | read through | Met |
| 3 | Two PID objects created and initialised | `main.cpp:280-283`: `pid_steer.Init(Kp, Ki, Kd, 1.2, -1.2)`, `pid_throttle.Init(..., 1.0, -1.0)` | gains recorded in every `runs/*/pid_run_config.txt` | Met |
| 4 | Proportional term | `PID::TotalError` `PTerm() = Kp * e` | `test_control.cpp` "proportional response and sign", "Kp-only" | Met, unit tested |
| 5 | Integral term, discrete | `PID::UpdateError` accumulates `e * dt` with conditional-integration anti-windup | tests "integral accumulates", "saturation and anti-windup", lower-limit mirror, gap case | Met, unit tested |
| 6 | Derivative term, discrete | `PID::UpdateError`, `(e - e_prev) / dt`, zero on the first sample | tests "derivative", "derivative sign", gap restart | Met, unit tested |
| 7 | Delta time from the simulator | `main.cpp` `new_delta_time = sim_time - prev_sim_time`; negative time resets; `UpdateDeltaTime` rejects non-positive, non-finite and over-1 s intervals | tests "invalid elapsed time", "gap" | Met |
| 8 | Steering error computed and commented | `main.cpp:432` `error_steer = wrap_angle(target.heading - vehicle_yaw)`; the starter's `error_steer = 0` placeholder is replaced | `runs/*/pid_telemetry.csv` columns `desired_heading`, `yaw`, `heading_error` | Met |
| 9 | Steering error sent to the PID and the output used | `main.cpp:435` `pid_steer.UpdateError`, output clamped and sent as `steer` | `steer_p/i/d` columns, `results/final/steering_pid_terms.png` | Met |
| 10 | Speed error computed and commented | `main.cpp:458` `error_throttle = desired_speed - velocity` | `speed_error` column | Met |
| 11 | Speed error sent to the PID, mapped to throttle/brake | `main.cpp:466-467`, `control::map_longitudinal` | pedal tests; `both_pedals_samples = 0` in every valid run of `reports/controller_comparison.csv` | Met |
| 12 | Stationary stage: vehicle does not move | `./run_main_pid.sh --stationary` forces brake 1, throttle 0, steer 0 | `project/results/stationary_stage.png` (speed 0 in CARLA) | Met, screenshot |
| 13 | Several gain sets tested, best chosen | `project/tune_sweep*.sh`, 22 archived runs (20 valid) | `reports/controller_comparison.csv`, `REPORT.md` section 4, `docs/CONTROLLER_EVALUATION.md` | Met. The gains are the best of those tested, not optimal |
| 14 | Plots of error and control output | `project/plot_pid.py`, `project/evaluation_plots.py` | `project/results/final/`, `project/results/evaluation/`, `runs/*/plots/` | Met |
| 15 | Analysis of the plots | `REPORT.md` section 2, `docs/CONTROLLER_EVALUATION.md` | text refers to the figures and the CSV | Met |
| 16 | Role of P, I and D | `REPORT.md` section 3 | steering Kp sweep (`results/evaluation/steering_kp_sweep.png`); steering Ki/Kd had no measurable effect; speed Ki = 0 worse | Met, with run evidence |
| 17 | Automatic tuning, pros and cons, improvements | `REPORT.md` sections 6-8 | proposed, not implemented; objective function defined in `CONTROLLER_EVALUATION.md` | Met as discussion only |
| 18 | Simulator video (course asks for a recording of the run) | `project/record_run.sh` | `project/runs/run18/tracking.mp4` (70 s, 1280x1280, real CARLA run) | Met |

## Things the rubric may be read to require that are only partly shown

* **"Best" gains.** Selected by manual one-factor-at-a-time search over 20 valid 90 s runs on one
  route. Repeats agree within about 0.01 rad (heading) and 0.05 m/s (speed). No claim of optimality or
  statistical significance is made.
* **Cross-track error.** The project computes it, but the logged value is NaN in 99 % of samples, so it
  is not used as evidence. Steering quality is judged by heading error, which does not guarantee
  lane position.
* **Collision / lane-keeping safety.** Not measured.
