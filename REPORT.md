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

**Experiments** — PENDING. Fill from `runs/<id>/pid_run_config.txt` and
`runs/<id>/plots/metrics.csv`. Do not add rows for runs that were not made.

| Run | Steer Kp/Ki/Kd | Speed Kp/Ki/Kd | Lookahead, clock | Speed RMSE (m/s) | Heading RMSE (rad) | Max heading error | Saturated % | Behaviour | Keep? why |
|---|---|---|---|---|---|---|---|---|---|
| run01 | | | 3.0, frame | | | | | | |

**Final gains** — PENDING. Current defaults are provisional:
steering 0.30 / 0.002 / 0.05, speed 0.25 / 0.05 / 0.0.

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
