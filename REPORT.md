# PID trajectory tracking: report

> **Status.** The code is written and checked outside CARLA. Everything marked
> **PENDING** needs a run on the Udacity VM. Replace those parts with what you
> actually observe, then delete this note.

## 1. Evidence

**Step 1, stationary vehicle** — PENDING

<!-- ![Stationary vehicle](project/results/stationary.png) -->

**Simulator video** — PENDING

<!-- [Trajectory tracking video](project/results/tracking.mp4) -->

## 2. What the plots show

The horizontal axis is the control iteration, not time.

| Plot | Variables | What to look for |
|---|---|---|
| steering | heading error [rad], steer command | oscillation, settling after curves, saturation |
| longitudinal | speed error [m/s], throttle, brake | start-up response, overshoot, throttle/brake switching |
| speed_tracking | reference and actual speed [m/s] | lag and steady offset |
| *_pid_terms | P, I and D contributions | which term drives the command, and when |
| cross_track_error | distance from the path [m] | only where the car is alongside the path |

<!--
![Steering](project/results/final/steering.png)
![Longitudinal](project/results/final/longitudinal.png)
![Speed tracking](project/results/final/speed_tracking.png)
![Steering terms](project/results/final/steering_pid_terms.png)
![Speed terms](project/results/final/longitudinal_pid_terms.png)
-->

**Observations** — PENDING (a few sentences per plot).

## 3. Role of P, I and D

* **Proportional** acts on the present error. More `Kp` reacts faster, but too much
  makes the car weave (steering) or jerk between throttle and brake (speed). On its
  own it can leave a steady offset, for example a speed slightly below target because
  some throttle is always needed against drag.
* **Integral** acts on accumulated past error. It removes steady offsets such as drag,
  slope or a steering bias. Too much causes overshoot and slow oscillation. It can
  "wind up" while the actuator is saturated, so the controller stops integrating then.
* **Derivative** acts on how fast the error is changing. It damps the response and
  reduces overshoot. It amplifies noise, and jumps when the aim point or the target
  speed changes suddenly.

**Seen in these runs** — PENDING (quote the P/I/D plots and the comparison plots).

## 4. How the gains were selected

Method: manual tuning, one parameter at a time, with fixed-length runs from a freshly
restarted CARLA. The classroom page mentions a recommended gain range, but the values
were missing from the instructions I had, so none are assumed.

1. Run the defaults to confirm the signs are right.
2. Steering: `Ki = Kd = 0`, try several `Kp`; keep the largest that does not weave.
3. Add `Kd` to damp the oscillation.
4. Add a small `Ki` only if the heading error stays on one side of zero.
5. Repeat 2–4 for speed, then check both together.

**Experiments.** Every run below was made in CARLA on the Udacity VM, 90 s, from a freshly
restarted simulator, with `REFERENCE_CLOCK=sim`. Logs, plots and a screenshot of each run
are in `project/runs/<id>/`. Each run changes one thing compared with the baseline run02
(steering 0.30/0.002/0.05, speed 0.25/0.05/0). "Speed RMSE" uses samples with a target
above 0.5 m/s; "after launch" skips the first 8 s of simulation time. "Stuck" counts
samples with speed below 0.1 m/s, a target of at least 1 m/s and throttle above 0.9.

| Run | Change vs run02 | Steer Kp/Ki/Kd | Speed Kp/Ki/Kd | Speed RMSE (m/s) | after launch | Max speed (m/s) | Heading RMSE (rad) | Stuck | Max x (m) |
|---|---|---|---|---|---|---|---|---|---|
| run01 | baseline gains, frame clock | 0.30/0.002/0.05 | 0.25/0.05/0 | 2.02 | - | 3.74 | 0.221 | 94 | 182 |
| run02 | baseline, sim clock | 0.30/0.002/0.05 | 0.25/0.05/0 | 1.01 | 0.91 | 4.79 | 0.163 | 0 | 236 |
| run03 | speed Ki 0 | - | - | invalid: no data logged (simulator did not start) | | | | | |
| run04 | speed Ki 0.02 | 0.30/0.002/0.05 | 0.25/0.02/0 | 1.04 | 0.95 | 4.63 | 0.155 | 0 | 230 |
| run05 | speed Kp 0.4, Ki 0.02 | 0.30/0.002/0.05 | 0.40/0.02/0 | 1.21 | 1.11 | 6.82 | 0.159 | 10 | 234 |
| run06 | steering Kp 0.5 | 0.50/0.002/0.05 | 0.25/0.05/0 | 1.00 | 0.91 | 4.68 | 0.102 | 0 | 234 |
| run07 | steering Kd 0.15 | 0.30/0.002/0.15 | 0.25/0.05/0 | 1.00 | 0.90 | 4.81 | 0.161 | 0 | 236 |
| run08 | speed Ki 0 (repeat of run03) | 0.30/0.002/0.05 | 0.25/0/0 | 1.29 | 1.24 | 4.02 | 0.145 | 0 | 199 |
| run09 | steering Kp 0.7 | 0.70/0.002/0.05 | 0.25/0.05/0 | 1.02 | 0.92 | 4.81 | 0.075 | 0 | 234 |
| run10 | steering Kp 0.5, Ki 0 | 0.50/0/0.05 | 0.25/0.05/0 | 1.00 | 0.91 | 4.80 | 0.106 | 0 | 235 |
| run11 | steering Kp 0.5, speed Kp 0.15 | 0.50/0.002/0.05 | 0.15/0.05/0 | 1.00 | 0.91 | 3.11 | 0.098 | 0 | 231 |
| run12 | steering Kp 0.5, speed Ki 0.1 | - | - | invalid: no data logged (simulator did not start) | | | | | |
| run13 | repeat of run06 | 0.50/0.002/0.05 | 0.25/0.05/0 | 1.00 | 0.90 | 4.76 | 0.105 | 0 | 235 |
| run14 | steering Kp 0.7, speed Kp 0.15 | 0.70/0.002/0.05 | 0.15/0.05/0 | 0.90 | 0.79 | 3.53 | 0.092 | 0 | 231 |
| run15 | steering Kp 1.0 | 1.00/0.002/0.05 | 0.25/0.05/0 | 1.00 | 0.91 | 4.75 | 0.056 | 0 | 234 |
| run16 | repeat of run14 | 0.70/0.002/0.05 | 0.15/0.05/0 | 0.95 | 0.85 | 3.52 | 0.083 | 0 | 231 |

run03 and run12 logged nothing because the simulator window stayed black; they are kept
in `runs/` as failures, are not used for any conclusion, and the CARLA warm-up delay in
`vm_experiment.sh` was raised from 20 s to 40 s afterwards (runs 14-16 started fine).

**What the experiments show**

* **Steering Kp is the gain that matters.** Heading RMSE fell steadily as Kp rose:
  0.163 (0.3), about 0.10 (0.5, two runs: 0.102 and 0.105), 0.075-0.092 (0.7, three runs),
  0.056 (1.0). Steering never saturated (largest |steer| 0.34), but the command changes
  a little more from step to step at higher Kp (RMS step 0.008 at Kp 0.3, 0.012-0.015
  at Kp 0.7, 0.016 at Kp 1.0).
* **Steering Ki and Kd made no measurable difference** (run10: Ki 0 gives 0.106 against
  0.102-0.105; run07: Kd 0.15 gives 0.161 against 0.163), so they stay small.
* **Speed Ki must not be zero.** With Ki 0 (run08) the speed error rose (1.29 against
  1.01) and the car got less far (x 199 against 236): without the integral some
  throttle is missing against drag. Ki 0.02 and 0.05 were similar.
* **A higher speed Kp is worse.** Kp 0.4 (run05) overshot to 6.8 m/s and the car
  stalled for 10 samples. Kp 0.15 gave the best speed error (0.90 and 0.95 over two runs).
* **The launch overshoot is not a gain problem.** In every run the speed jumps to
  about 4.5 m/s at the first start (3.1-3.5 m/s with speed Kp 0.15). The log shows why:
  the car reports speed 0 for about 0.6 s while the throttle is near 0.8, then the
  simulation clock jumps by about 1.7 s in one step. No gain setting removes a simulator
  stall, so it is reported, not tuned away.
* **Frame clock versus simulation clock.** run01 (frame clock) ended with the car
  stopped at x = 182 for 94 samples with throttle near 0.98. run02 with the simulation
  clock did not. It is one run each, so this is an observation, not proof, and the
  reason the car stopped in run01 was not diagnosed.

Run-to-run spread, from the repeats: heading RMSE 0.102 against 0.105 (Kp 0.5) and
0.092 against 0.083 (Kp 0.7), speed RMSE 0.90 against 0.95. Differences smaller than
about 0.01 rad or 0.05 m/s should not be read as real.

**Final gains.** Selected from these runs:
steering 0.70 / 0.002 / 0.05, speed 0.15 / 0.05 / 0.0, aim point 3.0 m, simulation clock.
Kp 1.0 had the lowest heading error, but it was a single run with more command
activity, so 0.7 was kept as the balance. Limits: one route, one 90 s length (about
235 m), one run per setting except the repeats shown, and no run with other
obstacles or speeds. These are the best of the tested values, not an optimum.

<!--
![Heading error comparison](project/results/compare/compare_heading_error.png)
![Speed error comparison](project/results/compare/compare_speed_error.png)
-->

## 5. Tracking and recovery

PENDING: start-up, speed changes, braking, curves, the manoeuvre around the parked
cars, and how quickly the heading error returned towards zero afterwards. Say whether
the route was completed and whether there were collisions.

## 6. Automatic tuning (proposed, not implemented)

**Coordinate search (Twiddle)** over `Kp, Ki, Kd` of one controller at a time.

* **Bounds:** for example steering Kp 0–1, Ki 0–0.05, Kd 0–0.5; speed Kp 0–1,
  Ki 0–0.3, Kd 0–0.2. These are my own search limits, not course values.
* **Repeatable trials:** reload the CARLA world, same spawn point and obstacles, fixed
  simulation time step in synchronous mode, same duration.
* **Cost:** `J = RMSE(error)/scale + w1 * mean|change in command| + w2 * saturated fraction`,
  plus a large penalty for collision, leaving the lane or not finishing.
* **Search:** raise one gain by its step; if `J` improves keep it and grow the step by
  1.1; otherwise try lowering it; if neither helps, shrink the step by 0.9.
* **Stop:** all steps below a tolerance, or after 60 trials.
* **Validation:** repeat the best gains on other spawn points, speeds and curves not
  used for tuning, several times, because simulator runs vary.

Bayesian optimisation would suit the same cost if each trial is expensive.

## 7. Model-free PID compared with model-based control

**Advantages of PID**

1. Needs no vehicle model or parameter identification.
2. Very cheap to compute and easy to implement, inspect and debug.
3. Can be tuned directly on the real system.

**Disadvantages**

1. Gains suit one operating range; behaviour changes with speed, load and road surface.
2. It only reacts to error. It cannot look ahead along the path or plan for a curve.
3. It handles actuator limits and delays poorly; a model-based method such as MPC can
   include them in the optimisation.
4. Steering and speed are tuned as separate loops although they interact.
5. No guarantee of stability or safety follows from the method itself.

## 8. Limitations and possible improvements

Limitations: actuator saturation, noisy measurements (hurts D), delay between
telemetry and command, uneven control intervals, nonlinear tyre and powertrain
behaviour, and a reference path that moves independently of the car.

Improvements, none of them implemented:

* gain scheduling by speed;
* a feed-forward term from path curvature and desired acceleration;
* a low-pass filter on the derivative, and derivative on measurement;
* a speed-dependent lookahead;
* a controller that uses lateral offset as well as heading, such as Stanley.

## 9. Checks done outside CARLA

* `project/tests/run_tests.sh` passes with g++ 9.4 on Ubuntu 20.04.
* The whole controller, planner included, compiled against small stand-ins for the
  CARLA, glog and uWebSockets headers, and ran a simple vehicle model and malformed
  inputs without crashing. This checks the software only. It is **not** simulator
  evidence, and the real build on the VM is still PENDING.

## 10. Rubric checklist

| Criterion | Where | Status |
|---|---|---|
| Linux command line build and test | README | PENDING on VM |
| README and comments | README, source | done |
| Compiles and creates two PID objects | `main.cpp`, `pid_controller.*` | PENDING real build |
| Discrete integrator and derivative | `PID::UpdateError` | done, unit tested |
| Class structure completed and used | `pid_controller.h`, `.cpp` | done |
| Speed and yaw errors, commented | `main.cpp` | done |
| Errors sent to PID, `error_steer = 0` removed | `main.cpp` | done |
| Several gains tested, best chosen | section 4 | PENDING |
| Plots in report | section 2 | PENDING |
| Plot analysis | section 2 | PENDING |
| Role of P, I, D | section 3 | theory done, plot references PENDING |
| Auto-tuning, pros and cons, improvements | sections 6–8 | done |
| Stationary screenshot and video | section 1 | PENDING |
