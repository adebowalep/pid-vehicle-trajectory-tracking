# Portfolio review

An honest assessment of this repository as a piece of engineering work, written to help decide what to polish or
say differently. It is a review of the evidence, not a score.

## What a reviewer will find convincing

* **Real simulator evidence.** 22 archived CARLA runs with telemetry, configuration and logs, a screen recording,
  and a captured environment record ([ENVIRONMENT.md](ENVIRONMENT.md)). Failed runs are kept and labelled.
* **Measured, reproducible numbers.** Every figure in the README comes from `reports/controller_comparison.csv`,
  which CI recomputes from the archived telemetry. Nothing is typed in by hand.
* **A defensible tuning story.** One-factor-at-a-time changes, repeats, and the cases where a change did nothing
  (steering Ki and Kd) are reported alongside the ones that worked.
* **Problems investigated rather than hidden.** The start-up overshoot was traced to a sampling gap, and the frame
  clock was shown to stall in 3 of 3 runs; both are documented with their limits.
* **Sound PID code with proportionate tests.** Time-step handling, anti-windup, non-finite inputs and pedal exclusivity are
  tested, and a mutation check shows the tests catch 8 of 8 inserted faults.
* **Proper CI scope.** C++ tests with two compilers and sanitizers; CARLA is not installed in CI.

## Weaknesses a reviewer may notice

1. **No cross-track error.** The most natural lateral metric is not available from the archived runs, so lane keeping is
   not demonstrated. This is the biggest gap and is stated in the README.
2. **Heading-only steering, no feed-forward.** Lag in the one sharp bend (peak 0.27-0.48 rad with the selected
   gains) is expected from the structure; it is explained but not removed.
3. **A 1.8 Hz control rate.** It limits what gains can do, and the 1.7 s gap that drives the start-up overshoot has an
   unexplained cause.
4. **One route, one speed profile, 90 s.** Generalisation is untested. Six repeats of the final gains are not a
   significance test.
5. **Manual, not optimal, tuning.** The offline ranking orders historical runs only; there is no closed-loop optimiser.
6. **The frame-clock stall mechanism is not proven.** The default was changed on the strength of 3 failures against none.
7. **Large derivative of Udacity material.** Planner, starter client and build files are Udacity's; the original
   contribution is the PID, the control glue, the evaluation and the tests. The README says so. The Udacity license
   limits redistribution, so the repository should stay private (or be reviewed) before it is shown publicly.
8. **The demo video is a raw screen recording** with a cropped panel and idle stretches. It is honest but not polished.
9. **Mermaid diagrams were written and checked by eye, not rendered** in this review; GitHub renders them, so look at the
   README on GitHub once.

## Suggested next steps, in order of value

1. Log the planned path (or the lateral offset) each cycle and report cross-track RMSE. This closes weakness 1.
2. Add a curvature feed-forward term and rerun the bend; this tests weakness 2 directly.
3. Cap the throttle at low speed after a restart to remove the gap overshoot, then compare to run18.
4. Re-record a short video with the full HUD visible and the speed plot beside it.
5. Add a second route or speed profile.

## How to present it

Describe it as: *PID steering and speed control in C++ for CARLA, tuned and evaluated on recorded runs, with the
limits of that evaluation stated.* Avoid "optimal", "robust" and "safe": the evidence supports tracking behaviour on one
route, not those claims.
