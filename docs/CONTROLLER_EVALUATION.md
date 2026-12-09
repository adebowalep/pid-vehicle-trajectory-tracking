# Controller evaluation

Quantitative evaluation of the steering and speed PID controllers from the archived CARLA
telemetry. Everything here is recomputed from `project/runs/*/pid_telemetry.csv` by
`project/analyze_runs.py`, and the numbers are in [`reports/controller_comparison.csv`](../reports/controller_comparison.csv).
No figure in this file was typed in by hand and none comes from outside the archived runs.

Regenerate without CARLA:

```bash
cd project && python3 analyze_runs.py --rank --plots results/evaluation
```

## 1. Data and inclusion rules

* **22 runs** are archived (run01 to run22); **20 are valid** and **2 are not**
  (run03, run12: the simulator window stayed black, no telemetry was logged). The invalid runs stay
  in the CSV with `valid = False` and are in no average, table or chart.
* A run is valid if its telemetry has at least 10 rows. Nothing else is removed. In particular the
  start-up transient is **kept** in every metric; metrics that skip it say so (`after8s`, `launch`).
* Of the valid runs, **17 use the simulation clock** (`REFERENCE_CLOCK=sim`) and **3 the original frame
  clock**. The frame-clock runs are not comparable (section 6, problem B) and are excluded from the gain
  comparison; they appear in their own table.
* All runs: 90 s, Town03, one route (spawn point 1), fixed 3 m/s planner target with stops and restarts.
  Gains are the only intended difference between runs.
* **Time base.** Every rate and weight uses `sim_time` (CARLA's clock), never the row number or the wall clock.
  Samples are not evenly spaced: about 0.17 s apart in the first 2 s, then a median of 0.56 s
  (1.8 Hz) for the rest of the run, with 4-7 gaps longer than 1 s per run (largest 1.73 s).
  The PID treats an interval over 1 s as a gap (no integration, derivative restarted).

## 2. Metric definitions

| Metric | Definition |
|---|---|
| RMSE(e) | sqrt( mean e_i^2 ) over samples. `tw` variant: sqrt( sum w_i e_i^2 / sum w_i ), w_i = t_i - t_(i-1) |
| MAE(e) | mean abs(e_i) |
| heading error | `heading_error` = wrap(desired heading - vehicle yaw), rad |
| speed error | `speed_error` = reference speed - speed, m/s. *moving*: reference > 0.5 m/s. *launch*: moving and t > 8 s |
| overshoot (cruise) | max(speed - 3 m/s) over samples whose reference is the constant 3 m/s target, start-up included |
| deceleration lag | max(speed - reference) while the planner lowers the target (reference between 0.5 and 3 m/s) |
| settling time | first launch: time from the first sample with reference >= 2.5 m/s until speed stays within +-0.3 m/s of the reference |
| steady-state error | mean(reference - speed) over 3 m/s samples with t > 10 s; positive means slower than the target |
| saturation | fraction of samples with abs(steer) >= 1, throttle >= 0.999, brake >= 0.999 (the 0.5 hold brake is not saturation) |
| steering / throttle variation | sum abs(u_i - u_(i-1)) / (t_end - t_start), command change per second |
| path length | sum of distances between consecutive logged (x, y) positions |
| cross-track error | **not computed**, see section 5 |

## 3. Results, simulation-clock runs

Heading and speed accuracy, overshoot, and actuator activity (steering and throttle variation are in
command units per second).

| run | steer Kp/Ki/Kd | speed Kp/Ki/Kd | samples | heading RMSE (rad) | max abs heading error (rad) | speed RMSE moving (m/s) | speed RMSE after 8 s (m/s) | overshoot above 3 m/s (m/s) | steer variation (1/s) | throttle variation (1/s) |
|---|---|---|---|---|---|---|---|---|---|---|
| run02 | 0.3/0.002/0.05 | 0.25/0.05/0 | 173 | 0.163 | 0.61 | 1.01 | 0.91 | 1.79 | 0.0085 | 0.138 |
| run04 | 0.3/0.002/0.05 | 0.25/0.02/0 | 176 | 0.155 | 0.48 | 1.04 | 0.95 | 1.63 | 0.0061 | 0.129 |
| run05 | 0.3/0.002/0.05 | 0.4/0.02/0 | 171 | 0.159 | 0.45 | 1.21 | 1.11 | 3.82 | 0.0067 | 0.262 |
| run06 | 0.5/0.002/0.05 | 0.25/0.05/0 | 175 | 0.102 | 0.45 | 1.00 | 0.91 | 1.68 | 0.0109 | 0.133 |
| run07 | 0.3/0.002/0.15 | 0.25/0.05/0 | 175 | 0.161 | 0.61 | 1.00 | 0.90 | 1.81 | 0.0090 | 0.132 |
| run08 | 0.3/0.002/0.05 | 0.25/0/0 | 177 | 0.145 | 0.39 | 1.29 | 1.24 | 1.02 | 0.0037 | 0.101 |
| run09 | 0.7/0.002/0.05 | 0.25/0.05/0 | 174 | 0.075 | 0.33 | 1.02 | 0.92 | 1.81 | 0.0124 | 0.139 |
| run10 | 0.5/0/0.05 | 0.25/0.05/0 | 174 | 0.106 | 0.48 | 1.00 | 0.91 | 1.80 | 0.0111 | 0.135 |
| run11 | 0.5/0.002/0.05 | 0.15/0.05/0 | 176 | 0.098 | 0.43 | 1.00 | 0.91 | 0.11 | 0.0089 | 0.073 |
| run13 | 0.5/0.002/0.05 | 0.25/0.05/0 | 175 | 0.105 | 0.49 | 1.00 | 0.90 | 1.76 | 0.0116 | 0.130 |
| run14 | 0.7/0.002/0.05 | 0.15/0.05/0 | 175 | 0.092 | 0.47 | 0.90 | 0.79 | 0.53 | 0.0137 | 0.073 |
| run15 | 1/0.002/0.05 | 0.25/0.05/0 | 174 | 0.057 | 0.30 | 1.00 | 0.91 | 1.75 | 0.0167 | 0.134 |
| run16 | 0.7/0.002/0.05 | 0.15/0.05/0 | 176 | 0.083 | 0.40 | 0.95 | 0.85 | 0.52 | 0.0121 | 0.073 |
| run17 | 0.7/0.002/0.05 | 0.15/0.05/0 | 176 | 0.085 | 0.42 | 0.95 | 0.85 | 0.50 | 0.0125 | 0.073 |
| run18 | 0.7/0.002/0.05 | 0.15/0.05/0 | 175 | 0.072 | 0.32 | 1.00 | 0.91 | 0.00 | 0.0102 | 0.073 |
| run21 | 0.7/0.002/0.05 | 0.15/0.05/0 | 175 | 0.067 | 0.27 | 1.00 | 0.92 | 0.04 | 0.0093 | 0.072 |
| run22 | 0.7/0.002/0.05 | 0.15/0.05/0 | 176 | 0.068 | 0.28 | 1.00 | 0.91 | 0.08 | 0.0096 | 0.072 |

Longitudinal behaviour:

| run | settling, first launch (s) | steady-state speed error (m/s) | deceleration lag (m/s) | throttle saturated | brake saturated | stopped samples held by brake | stuck samples |
|---|---|---|---|---|---|---|---|
| run02 | 8.2 | 0.09 | 1.55 | 0.0 % | 0.0 % | 100 % | 0 |
| run04 | 18.7 | 0.36 | 1.43 | 0.0 % | 0.0 % | 100 % | 0 |
| run05 | 20.7 | 0.38 | 1.03 | 5.9 % | 2.3 % | 100 % | 10 |
| run06 | 8.6 | 0.09 | 1.59 | 0.0 % | 0.0 % | 100 % | 0 |
| run07 | 8.6 | 0.09 | 1.56 | 0.0 % | 0.0 % | 100 % | 0 |
| run08 | n/a | 0.90 | 0.66 | 0.0 % | 0.0 % | 100 % | 0 |
| run09 | 8.7 | 0.09 | 1.55 | 0.0 % | 0.0 % | 100 % | 0 |
| run10 | 8.7 | 0.09 | 1.56 | 0.0 % | 0.0 % | 100 % | 0 |
| run11 | 7.8 | 0.05 | 1.70 | 0.0 % | 0.0 % | 100 % | 0 |
| run13 | 8.0 | 0.09 | 1.59 | 0.0 % | 0.0 % | 100 % | 0 |
| run14 | 7.8 | 0.03 | 1.71 | 0.0 % | 0.0 % | 100 % | 0 |
| run15 | 8.0 | 0.09 | 1.56 | 0.0 % | 0.0 % | 100 % | 0 |
| run16 | 7.7 | 0.04 | 1.71 | 0.0 % | 0.0 % | 100 % | 0 |
| run17 | 7.8 | 0.04 | 1.72 | 0.0 % | 0.0 % | 100 % | 0 |
| run18 | 7.8 | 0.05 | 1.73 | 0.0 % | 0.0 % | 100 % | 0 |
| run21 | 7.8 | 0.05 | 1.71 | 0.0 % | 0.0 % | 100 % | 0 |
| run22 | 7.9 | 0.05 | 1.72 | 0.0 % | 0.0 % | 100 % | 0 |

Throttle and brake were never applied together in any sample of any valid run
(`both_pedals_samples = 0`). Steering never saturated (the largest command in any simulation-clock run is
0.34 of 1.0).

Figures (all against simulation time):

| | |
|---|---|
| ![metrics](../project/results/evaluation/comparison_metrics.png) | Heading RMSE, speed RMSE, overshoot and steering variation for every valid sim-clock run, coloured by configuration |
| ![speed](../project/results/evaluation/speed_tracking_comparison.png) | Speed against reference: baseline, selected gains, speed Kp 0.40 (high-gain overshoot), speed Ki = 0 |
| ![kp sweep](../project/results/evaluation/steering_kp_sweep.png) | Heading error and steer command for steering Kp 0.3, 0.5, 0.7, 1.0 with all else equal |
| ![tradeoff](../project/results/evaluation/tracking_vs_smoothness.png) | Heading RMSE against steering variation |
| ![startup](../project/results/evaluation/startup_transient.png) | Start-up: speed, throttle and the time between samples |
| ![period](../project/results/evaluation/control_period.png) | Distribution of the time between control samples |
| ![bend](../project/results/evaluation/bend_run18.png) | Desired and actual heading through the bend, run18 |

## 4. What the data supports

**Baseline against selected gains.** Baseline is run02 (steering 0.3/0.002/0.05, speed 0.25/0.05/0). Selected
gains (steering 0.70/0.002/0.05, speed 0.15/0.05/0) were run 6 times with the simulation clock
(run14, run16, run17, run18, run21, run22):

| | baseline run02 | selected, range over 6 runs | selected, mean |
|---|---|---|---|
| heading RMSE (rad) | 0.163 | 0.067 to 0.092 | 0.078 |
| max abs heading error (rad) | 0.609 | 0.268 to 0.475 | 0.359 |
| speed RMSE after 8 s (m/s) | 0.912 | 0.789 to 0.915 | 0.872 |
| overshoot above 3 m/s (m/s) | 1.789 | 0.000 to 0.526 | 0.278 |
| steering variation (1/s) | 0.0085 | 0.0093 to 0.0137 | 0.0112 |
| steady-state speed error (m/s) | 0.093 | 0.034 to 0.049 | 0.042 |

* **Heading tracking improved with steering Kp.** Heading RMSE falls from about 0.16 rad (Kp 0.3) to about 0.10
  (0.5), 0.067-0.092 (0.7) and 0.056 (1.0, a single run). At Kp 1.0 the steering variation is the highest of
  all runs, which is why 0.7 was kept as the compromise. Steering Ki (0.002 to 0) and Kd (0.05 to 0.15) changed
  nothing measurable: they are inside the run-to-run spread.
* **Speed tracking.** RMSE against the planner's target is about 0.9 m/s for every reasonable setting and is
  dominated by the planner's own target steps (3 to 1 to 0 m/s), where the car cannot slow as fast as the
  target drops (deceleration lag 1.0-1.8 m/s). Gains barely move it. What gains do change is overshoot after
  a restart: speed Kp 0.40 (run05) overshot by 3.8 m/s and saturated the throttle in 6 % of its samples; speed Kp 0.25
  by 1.5-1.8 m/s; speed Kp 0.15 by 0.00 to 0.53 m/s. Removing the speed integral (run08)
  made speed RMSE worse (1.24 against 0.91 m/s after 8 s), the steady-state error larger (0.90 m/s)
  and the run shorter (135 m against about 195 m).
* **Actuator activity.** Steering variation rises with Kp (see the sweep table in section 6C: 0.006-0.009 per second at Kp 0.3,
  0.009-0.014 at 0.7, 0.017 at 1.0). Throttle variation is about half as large with speed Kp 0.15 (0.073) as with 0.25 (0.13).
  Only run05 saturated an actuator.
* **Repeatability.** The selected gains reproduce: heading RMSE 0.067 to 0.092 rad and speed RMSE after
  8 s 0.789 to 0.915 m/s over 6 runs, and the 0.5 steering Kp pair (run06 and run13) agrees to
  0.003 rad. The spread of a repeated configuration (about 0.025 rad in heading RMSE for the selected gains) is
  as large as the difference between neighbouring steering gains (0.5 against 0.7), so the ranking of
  neighbouring settings is not resolved by these runs. **Five or six repeats do not support a claim of
  statistical significance** and none is made. Everything is one 90 s route in one simulator build.
* **Steady-state error and the integral term.** More than 10 s into a 3 m/s cruise segment the speed error is
  0.042 m/s on average with the selected gains (0.034 to 0.049), about 1-2 % of the target.
  It depends on the speed integral gain: Ki 0.05 gives about 0.09 m/s (run02), Ki 0.02 gives
  0.36 m/s (run04), and Ki 0 gives 0.90 m/s (run08). That is the clearest
  evidence in the archive of what the I term does. (An earlier version of this metric included the restart
  transients and overstated the error at 0.3-0.4 m/s; it was corrected before publication.)

**Selection rationale.** Steering Kp 0.7 gives most of the heading gain of Kp 1.0 with less steering activity and
was repeated; speed Kp 0.15 removes the start-up overshoot that 0.25 and 0.40 show. They were selected by
manual one-factor-at-a-time search, which finds neither interactions nor an optimum. They are the best of the
settings that were tried.

## 5. Cross-track error: not available

The controller logs `cross_track_error`, but it is NaN in 99 % of the samples (7 or fewer
values per run): the evaluation only returns a value when the car is alongside a segment of the short planned path,
and the planned path itself is not saved. So **no cross-track RMSE or maximum can be reported from the archived
runs**. I tried rebuilding a path from the logged aim points; it reads 3 m at standstill and about 5 m in the
bend, which are artefacts, so I did not use it.

Consequences: steering quality is judged by heading error only. A small heading error does not guarantee a small
lateral offset, and **these results say nothing about lane keeping or lane-departure safety**. To measure it
properly the controller would have to log the reference polyline (or the lateral offset computed against the full
path) each cycle. That is a small change to `main.cpp` and the first thing to do before further tuning.

## 6. The documented problems

### A. Start-up speed overshoot

Every restart from standstill follows the same sequence (figure `startup_transient.png`): the car is held at
speed 0 while the speed PID commands throttle, then **the simulation clock jumps by about 1.7 s between two
consecutive samples**, and when control resumes the car is already at 2.3-5.6 m/s.

* In the archived runs the largest overshoot samples all sit directly after a 1.7 s gap. In run02 the three highest
  (4.79, 4.74, 4.49 m/s) follow gaps of 1.70, 1.72 and 1.72 s; the throttle commanded just before the gap was 0.71,
  0.69 and 0.85.
* The size of the overshoot follows the throttle commanded before the gap: speed Kp 0.40 sent 1.0 and reached
  5.6 m/s; Kp 0.25 sent 0.85 and reached 4.5; Kp 0.15 sent 0.54 and reached 2.6 (run18, no overshoot).
* So the **cause is a sampling gap during which the last command stays applied**, not an unstable PID. Gains change
  how large the effect is. The PID itself handles the gap correctly: it adds nothing to the integral across it and
  restarts the derivative (`PID::UpdateDeltaTime`, tested).
* What produces the gap is not established. It happens at the same points of the route (after stops) in every run, so a
  planner or client hitch at the restart is likely, but I did not instrument it.
* A fix that does not depend on tuning, not implemented: limit the throttle slew and the throttle at speeds below
  about 1 m/s, or hold the previous throttle only for one nominal period. It would need a simulator re-run to validate.

### B. Frame clock against simulation clock

The original client moves the reference path 0.05 s per rendered frame; the VM renders about 55 frames/s, so the
reference runs ahead of the car. Run01 (frame clock) stalled for 94 samples. To test whether that is
reproducible, two more frame-clock runs were done on the VM (run19: run01's gains, run20: the selected gains):

| run | clock | steer | speed | samples | median interval (s) | route covered (m) | max speed (m/s) | stuck samples | heading RMSE (rad) |
|---|---|---|---|---|---|---|---|---|---|
| run01 | frame | 0.3/0.002/0.05 | 0.25/0.05/0 | 271 | 0.33 | 117 | 3.74 | 94 | 0.221 |
| run02 | sim | 0.3/0.002/0.05 | 0.25/0.05/0 | 173 | 0.56 | 197 | 4.79 | 0 | 0.163 |
| run17 | sim | 0.7/0.002/0.05 | 0.15/0.05/0 | 176 | 0.56 | 196 | 3.50 | 0 | 0.085 |
| run18 | sim | 0.7/0.002/0.05 | 0.15/0.05/0 | 175 | 0.56 | 190 | 3.00 | 0 | 0.072 |
| run19 | frame | 0.3/0.002/0.05 | 0.25/0.05/0 | 264 | 0.35 | 119 | 3.72 | 59 | 0.677 |
| run20 | frame | 0.7/0.002/0.05 | 0.15/0.05/0 | 267 | 0.34 | 120 | 3.00 | 88 | 0.235 |
| run21 | sim | 0.7/0.002/0.05 | 0.15/0.05/0 | 175 | 0.56 | 190 | 3.04 | 0 | 0.067 |
| run22 | sim | 0.7/0.002/0.05 | 0.15/0.05/0 | 176 | 0.56 | 192 | 3.08 | 0 | 0.068 |

* **Reproducible: 3 of 3 frame-clock runs stall and 0 of 16 sim-clock runs with comparable gains do** (run05, with speed Kp 0.40, has 10 stuck samples
  of a different kind and is discussed in A). The frame-clock runs cover about 118-120 m of route against about 190-198 m.
* The stall happens at the same place each time: the car ends up at rest at x = 180-183 m, y = 13.8 m, heading
  0.52-0.56 rad, with throttle 0.5-0.9 applied for about 30 s. In run01 and run19 the speed fell from 3.1 and 3.6 m/s
  to 0.01 m/s **within one 0.3-0.4 s sample with no braking**. That looks like hitting something. No collision
  sensor was logged, so I do not claim it.
* The frame-clock car is at y = 13.8 where the sim-clock car at the same x is at y of about 9.4: it cut the corner. The probable cause
  is the reference path running ahead of the car, which pulls the aim point off the road; I did not isolate it further.
* **Decision:** the default is now the simulation clock (`simulatorAPI.py`); `REFERENCE_CLOCK=frame` restores the original.
  This is based on 3 failures against none, not on a fully understood mechanism.

### C. Curved-road tracking

The route has one sharp right bend at x = 225-230 m (the heading turns 1.26 rad, about 72 degrees, in 7.5 s).

* The desired heading rotates at about 0.17 rad/s there. The yaw rate per unit steer measured in run18 is about 1.1 rad/s,
  so a loop with proportional gain 0.7 and no feed-forward is expected to lag by about 0.17 / (0.7 x 1.1) = 0.22 rad. The measured peaks are
  0.27-0.61 rad (0.32 in run18). This is a back-of-envelope check, not a model; it only shows that the order of magnitude
  is a tracking lag on a ramp, not an instability.
* The peak error and the time to return below 0.05 rad fall with Kp; the clean sweep (all other gains equal) is
  in the table below. Over all sim-clock runs the peak is 0.27-0.61 rad.

| steering Kp | run | heading RMSE (rad) | peak abs heading error (rad) | time back below 0.05 rad (s) | steer variation (1/s) | largest step between samples | steer sign changes |
|---|---|---|---|---|---|---|---|
| 0.3 | run02 | 0.163 | 0.61 | 15.0 | 0.0085 | 0.042 | 8 |
| 0.5 | run06 | 0.102 | 0.45 | 10.4 | 0.0109 | 0.058 | 10 |
| 0.5 | run13 | 0.105 | 0.49 | 9.3 | 0.0116 | 0.059 | 10 |
| 0.7 | run09 | 0.075 | 0.33 | 7.4 | 0.0124 | 0.067 | 13 |
| 1 | run15 | 0.057 | 0.30 | 6.9 | 0.0167 | 0.090 | 15 |

* Steering never exceeds 0.34, so the actuator is not the limit. More proportional gain or a curvature feed-forward
  would reduce the lag; the second is listed as future work, not implemented.
* **Is it a control problem?** It is the expected limit of this controller structure. It does not show instability
  or saturation. Whether the lateral offset in the bend was acceptable cannot be said (section 5).

### D. Control smoothness

* Largest change of the steer command between two samples over all sim-clock runs: 0.09, against a
  command range of 2 (see the table in C for the sweep). No abrupt steering.
* Steer sign changes while the car is moving: 7-15 per run over about 60 s of driving, rising with Kp (table
  in C): the slow wander of a lane-following car at roughly one crossing per 4-8 s, not an oscillation.
* **Limit of this evidence:** the controller sees a sample every 0.56 s, so anything faster than about 0.9 Hz is
  invisible in the telemetry. A fast oscillation between samples would not show.
* Lower heading RMSE comes with higher steering variation (`tracking_vs_smoothness.png`); the minimum RMSE
  run (Kp 1.0) is the least smooth, so RMSE alone would pick the wrong gain for comfort.

## 7. Frame-clock runs

Excluded from sections 3-4. See problem B. Their metrics are in the CSV.

## 8. Automatic tuning

The report proposes Twiddle or Bayesian optimisation. Neither is implemented. What the recorded metrics allow:

**Objective (lower is better), per run, each term divided by the same term of a reference run (run02):**

J = 0.30 H + 0.25 S + 0.10 V + 0.20 O + 0.15 P

H heading RMSE, S speed RMSE after 8 s, V steering variation, O max overshoot above 3 m/s (floored at 0.25 m/s),
P reference path length / run path length (so covering less route costs more). A run with 10 or more stuck samples gets +10.
The weights are a judgement, not a result; a different set can reorder close runs.

**Offline re-ranking of the 17 archived runs** (`analyze_runs.py --rank`). This only orders historical runs. It is **not
closed-loop tuning**: it cannot propose gains it has not seen, and each term is noisy at the level shown in section 4.

| run | gains (steer Kp/Ki/Kd, speed Kp/Ki/Kd) | J |
|---|---|---|
| run21 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.667 |
| run22 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.671 |
| run18 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.685 |
| run11 | 0.5/0.002/0.05, 0.15/0.05/0 | 0.717 |
| run16 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.738 |
| run17 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.744 |
| run14 | 0.7/0.002/0.05, 0.15/0.05/0 | 0.755 |
| run09 | 0.7/0.002/0.05, 0.25/0.05/0 | 0.889 |
| run15 | 1/0.002/0.05, 0.25/0.05/0 | 0.893 |
| run06 | 0.5/0.002/0.05, 0.25/0.05/0 | 0.902 |
| run13 | 0.5/0.002/0.05, 0.25/0.05/0 | 0.922 |
| run10 | 0.5/0/0.05, 0.25/0.05/0 | 0.926 |
| run04 | 0.3/0.002/0.05, 0.25/0.02/0 | 0.963 |
| run08 | 0.3/0.002/0.05, 0.25/0/0 | 0.982 |
| run02 | 0.3/0.002/0.05, 0.25/0.05/0 | 1.000 |
| run07 | 0.3/0.002/0.15, 0.25/0.05/0 | 1.001 |
| run05 | 0.3/0.002/0.05, 0.4/0.02/0 | 11.260 |

The selected gains lead, and the next closest configuration (run11: steering 0.5, speed 0.15) shows that, under this J,
the speed gain mattered more than the steering gain.

**How an optimiser could use it.** Run each candidate for 90 s from a restarted simulator, compute the four metrics from
`pid_telemetry.csv`, score J, discard runs that log nothing, and repeat at least three times per candidate because the
spread is of the same size as the differences. Twiddle fits one-factor-at-a-time tuning; Bayesian optimisation needs
fewer runs but a noise model. Each evaluation costs about 3.5 minutes on this VM, so 30 evaluations is about 2 hours.

## 9. Limits of this evaluation

* One route, one map, one speed target, one simulator build, 90 s runs.
* Control rate about 1.8 Hz in simulation time; behaviour at a faster rate is not covered.
* No cross-track error, collision or lane-keeping data.
* Selected gains are manually tuned. They are not optimal and the evidence cannot show that they are.
* No disturbance-recovery experiment and no second speed target or route was run: the speed target comes from the
  planner and a disturbance would need new code, so I left them out rather than add an experiment framework.
