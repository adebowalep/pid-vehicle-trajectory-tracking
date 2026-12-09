// Isolated checks for the PID class and the control helpers. No CARLA needed.
// Run from project/:  ./tests/run_tests.sh
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include "control_utils.h"
#include "pid_controller.h"

static int failures = 0;

#define CHECK(condition)                                                   \
  do {                                                                     \
    if (!(condition)) {                                                    \
      std::cerr << "FAIL line " << __LINE__ << ": " #condition "\n";       \
      ++failures;                                                          \
    }                                                                      \
  } while (0)

static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

static double step(PID& pid, double error, double dt) {
  pid.UpdateDeltaTime(dt);
  pid.UpdateError(error);
  return pid.TotalError();
}

int main() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double pi = control::kPi;

  {  // proportional response and sign
    PID pid;
    pid.Init(2.0, 0.0, 0.0, 10.0, -10.0);
    CHECK(near(step(pid, 1.5, 0.1), 3.0));
    CHECK(near(step(pid, -1.5, 0.1), -3.0));
  }
  {  // integral accumulates error * time
    PID pid;
    pid.Init(0.0, 1.0, 0.0, 10.0, -10.0);
    CHECK(near(step(pid, 2.0, 0.1), 0.2));
    CHECK(near(step(pid, 2.0, 0.5), 1.2));
  }
  {  // derivative: zero on first sample, then change / time
    PID pid;
    pid.Init(0.0, 0.0, 1.0, 100.0, -100.0);
    CHECK(near(step(pid, 5.0, 0.1), 0.0));
    CHECK(near(step(pid, 6.0, 0.1), 10.0));
  }
  {  // saturation and anti-windup
    PID pid;
    pid.Init(0.5, 1.0, 0.0, 1.0, -1.0);
    for (int k = 0; k < 100; ++k) CHECK(step(pid, 10.0, 0.1) <= 1.0);
    CHECK(near(pid.ITerm(), 0.0));             // nothing wound up
    CHECK(step(pid, -0.5, 0.1) < 0.0);         // reacts at once
  }
  {  // integration stops once the limit is reached
    PID pid;
    pid.Init(0.0, 1.0, 0.0, 1.0, -1.0);
    for (int k = 0; k < 100; ++k) step(pid, 1.0, 0.3);
    CHECK(pid.ITerm() <= 1.0 && pid.ITerm() > 0.5);
  }
  {  // initialisation and reset
    PID fresh;
    CHECK(near(fresh.TotalError(), 0.0));
    PID pid;
    pid.Init(1.0, 1.0, 1.0, 10.0, -10.0);
    step(pid, 1.0, 0.1);
    step(pid, 2.0, 0.1);
    pid.Reset();
    CHECK(near(pid.TotalError(), 0.0));
    CHECK(near(step(pid, 3.0, 0.1), 3.0 + 0.3));  // no stale derivative
  }
  {  // invalid elapsed time
    PID pid;
    pid.Init(1.0, 1.0, 1.0, 100.0, -100.0);
    CHECK(near(pid.UpdateDeltaTime(0.1), 0.1));
    for (double bad : {0.0, -1.0, nan, inf, 50.0}) CHECK(near(pid.UpdateDeltaTime(bad), 0.0));
    step(pid, 1.0, 0.1);
    const double integral = pid.ITerm();
    for (double bad : {0.0, -1.0, nan, inf, 50.0}) {
      CHECK(std::isfinite(step(pid, 2.0, bad)));
      CHECK(near(pid.ITerm(), integral));
      CHECK(near(pid.DTerm(), 0.0));
    }
  }
  {  // a repeated time stamp keeps the older sample for the next derivative
    PID pid;
    pid.Init(0.0, 0.0, 1.0, 100.0, -100.0);
    step(pid, 1.0, 0.1);
    step(pid, 2.0, 0.0);
    CHECK(near(step(pid, 3.0, 0.1), 20.0));
  }
  {  // a non-finite error never poisons the state
    PID pid;
    pid.Init(1.0, 1.0, 1.0, 10.0, -10.0);
    step(pid, nan, 0.1);
    CHECK(std::isfinite(pid.TotalError()));
    CHECK(std::isfinite(step(pid, 1.0, 0.1)));
  }
  {  // heading wrap across +/- pi
    CHECK(near(control::wrap_angle(0.1), 0.1));
    CHECK(near(control::wrap_angle(2 * pi - 0.1), -0.1));
    CHECK(near(control::wrap_angle((-pi + 0.01) - (pi - 0.01)), 0.02));
  }
  {  // desired-heading geometry and steering sign (+y is right in CARLA)
    const std::vector<double> x = {0, 2, 4, 6};
    const std::vector<double> right = {0, 2, 4, 6};
    const std::vector<double> left = {0, -2, -4, -6};
    auto a = control::select_heading_target(x, right, 0, 0, 0.0, 3.0);
    auto b = control::select_heading_target(x, left, 0, 0, 0.0, 3.0);
    CHECK(a.valid && near(a.heading, pi / 4) && near(a.x, 4.0));
    CHECK(b.valid && near(b.heading, -pi / 4));
  }
  {  // points behind the car are ignored; short paths use the farthest point
    const std::vector<double> x = {-8, -4, 1, 2};
    const std::vector<double> y = {0, 0, 0, 0};
    auto t = control::select_heading_target(x, y, 0, 0, 0.0, 3.0);
    CHECK(t.valid && near(t.x, 2.0));
  }
  {  // car past the whole path: follow the last segment's direction
    const std::vector<double> x = {-8, -4};
    const std::vector<double> y = {0, 0};
    auto t = control::select_heading_target(x, y, 0, 0, 0.0, 3.0);
    CHECK(t.valid && near(t.heading, 0.0));
  }
  {  // empty, mismatched and degenerate trajectories
    CHECK(!control::valid_trajectory({}, {}, {}));
    CHECK(!control::valid_trajectory({1, 2}, {1}, {1, 2}));
    CHECK(!control::valid_trajectory({nan}, {1}, {1}));
    CHECK(control::valid_trajectory({1}, {1}, {0}));
    CHECK(!control::select_heading_target({}, {}, 0, 0, 0, 3.0).valid);
    CHECK(!control::select_heading_target({5, 5}, {5, 5}, 5, 5, 0, 3.0).valid);
  }
  {  // cross-track error: positive to the right of the path
    CHECK(near(control::cross_track_error({0, 10}, {0, 0}, 5, 2), 2.0));
    CHECK(near(control::cross_track_error({0, 10}, {0, 0}, 5, -2), -2.0));
    CHECK(std::isnan(control::cross_track_error({0, 10}, {0, 0}, -5, 0)));
  }
  {  // pedal mapping
    auto go = control::map_longitudinal(0.4);
    auto stop = control::map_longitudinal(-0.7);
    auto over = control::map_longitudinal(3.0);
    auto bad = control::map_longitudinal(nan);
    CHECK(near(go.throttle, 0.4) && near(go.brake, 0.0));
    CHECK(near(stop.throttle, 0.0) && near(stop.brake, 0.7));
    CHECK(near(over.throttle, 1.0) && near(over.brake, 0.0));
    CHECK(near(bad.throttle, 0.0) && near(bad.brake, 1.0));
  }

  // ---- PID internals: more cases ------------------------------------------------
  {  // Kp-only: output follows the error at every step and is clamped on both sides
    PID pid;
    pid.Init(0.5, 0.0, 0.0, 1.0, -1.0);
    CHECK(near(step(pid, 1.0, 0.5), 0.5));
    CHECK(near(step(pid, 4.0, 0.5), 1.0));    // upper clamp
    CHECK(near(step(pid, -9.0, 0.5), -1.0));  // lower clamp
    CHECK(near(pid.ITerm(), 0.0) && near(pid.DTerm(), 0.0));
  }
  {  // limits given in the wrong order are corrected, not inverted
    PID pid;
    pid.Init(1.0, 0.0, 0.0, -1.0, 1.0);
    CHECK(near(step(pid, 5.0, 0.1), 1.0));
    CHECK(near(step(pid, -5.0, 0.1), -1.0));
  }
  {  // integral cancels when the error changes sign
    PID pid;
    pid.Init(0.0, 1.0, 0.0, 10.0, -10.0);
    step(pid, 1.0, 0.5);
    CHECK(near(step(pid, -1.0, 0.5), 0.0));
  }
  {  // derivative sign: falling error gives a negative D term
    PID pid;
    pid.Init(0.0, 0.0, 2.0, 100.0, -100.0);
    step(pid, 3.0, 0.5);
    CHECK(near(step(pid, 1.0, 0.5), -8.0));  // 2 * (1 - 3) / 0.5
  }
  {  // lower-limit anti-windup mirrors the upper one
    PID pid;
    pid.Init(0.5, 1.0, 0.0, 1.0, -1.0);
    for (int k = 0; k < 100; ++k) CHECK(step(pid, -10.0, 0.1) >= -1.0);
    CHECK(near(pid.ITerm(), 0.0));
    CHECK(step(pid, 0.5, 0.1) > 0.0);
  }
  {  // a gap longer than kMaxDeltaTime: no integration, and the derivative restarts
    // from the first sample after the gap instead of spanning it
    PID pid;
    pid.Init(0.0, 1.0, 1.0, 100.0, -100.0);
    step(pid, 1.0, 0.5);
    const double integral = pid.ITerm();
    step(pid, 5.0, 3.0);                          // 3 s gap
    CHECK(near(pid.ITerm(), integral));           // integral kept, nothing added
    CHECK(near(pid.DTerm(), 0.0));                // no derivative across the gap
    step(pid, 5.5, 0.5);                          // first normal sample after the gap
    CHECK(near(pid.DTerm(), 1.0));                // (5.5 - 5.0) / 0.5
  }
  {  // exactly kMaxDeltaTime is still a usable interval
    PID pid;
    pid.Init(0.0, 1.0, 0.0, 10.0, -10.0);
    CHECK(near(pid.UpdateDeltaTime(PID::kMaxDeltaTime), PID::kMaxDeltaTime));
  }
  {  // Init() on a used controller clears all state and applies the new gains
    PID pid;
    pid.Init(1.0, 1.0, 1.0, 10.0, -10.0);
    step(pid, 1.0, 0.1);
    step(pid, 2.0, 0.1);
    pid.Init(2.0, 0.0, 0.0, 10.0, -10.0);
    CHECK(near(pid.TotalError(), 0.0));
    CHECK(near(step(pid, 1.0, 0.1), 2.0));
  }
  {  // after a non-finite error the derivative restarts: no spike on the next sample
    PID pid;
    pid.Init(0.0, 0.0, 1.0, 100.0, -100.0);
    step(pid, 1.0, 0.1);
    step(pid, inf, 0.1);
    CHECK(near(step(pid, 50.0, 0.1), 0.0));
  }
  {  // very small and large (but valid) intervals stay finite
    PID pid;
    pid.Init(1.0, 1.0, 1.0, 10.0, -10.0);
    for (double dt : {1e-9, 1e-6, 0.5, 1.0}) CHECK(std::isfinite(step(pid, 0.3, dt)));
  }

  // ---- Steering geometry: more cases ---------------------------------------------
  {  // wrap_angle at the +/- pi seam and for large angles
    CHECK(near(std::fabs(control::wrap_angle(pi)), pi));
    CHECK(near(std::fabs(control::wrap_angle(-pi)), pi));
    CHECK(near(control::wrap_angle(10 * pi + 0.25), 0.25));
    CHECK(near(control::wrap_angle(-7 * pi + 0.25), -pi + 0.25));
  }
  {  // straight road, car already pointing along it: zero heading
    std::vector<double> x, y;
    for (int k = 0; k < 20; ++k) { x.push_back(k); y.push_back(5.0); }
    auto t = control::select_heading_target(x, y, 0.0, 5.0, 0.0, 3.0);
    CHECK(t.valid && near(t.heading, 0.0) && near(t.x, 3.0));
  }
  {  // car 2 m to the -y side of a straight path: target heading points back to it
    std::vector<double> x, y;
    for (int k = 0; k < 20; ++k) { x.push_back(k); y.push_back(0.0); }
    auto t = control::select_heading_target(x, y, 0.0, -2.0, 0.0, 4.0);
    CHECK(t.valid && t.heading > 0.0);  // +heading = steer right (+y), towards the path
  }
  {  // curved path (circle, radius 20 m, turning right): heading grows along the arc
    std::vector<double> x, y;
    for (int k = 0; k <= 30; ++k) {
      const double a = k * 0.05;
      x.push_back(20.0 * std::sin(a));
      y.push_back(20.0 * (1.0 - std::cos(a)));
    }
    auto t = control::select_heading_target(x, y, 0.0, 0.0, 0.0, 3.0);
    CHECK(t.valid && t.heading > 0.0 && t.heading < 0.2);
    const double yaw10 = std::atan2(y[10] - y[9], x[10] - x[9]);
    auto later = control::select_heading_target(x, y, x[10], y[10], yaw10, 3.0);
    CHECK(later.valid && later.heading > t.heading);
  }
  {  // car facing west (yaw = pi): "in front" is towards -x
    const std::vector<double> x = {-1, -2, -3.5, -6};
    const std::vector<double> y = {0, 0, 0, 0};
    auto t = control::select_heading_target(x, y, 0.0, 0.0, pi, 3.0);
    CHECK(t.valid && near(t.x, -3.5));
    CHECK(near(std::fabs(t.heading), pi));
  }
  {  // vehicle behind the reference start: steer towards the path's first usable point
    const std::vector<double> x = {10, 12, 14};
    const std::vector<double> y = {0, 0, 0};
    auto t = control::select_heading_target(x, y, 0.0, 0.0, 0.0, 3.0);
    CHECK(t.valid && near(t.heading, 0.0) && near(t.x, 10.0));
  }
  {  // duplicate and too-close points give no direction and do not hide a later point
    const std::vector<double> x = {0.1, 0.1, 0.2, 6.0};
    const std::vector<double> y = {0.0, 0.0, 0.0, 0.0};
    auto t = control::select_heading_target(x, y, 0.0, 0.0, 0.0, 3.0);
    CHECK(t.valid && near(t.x, 6.0));
  }
  {  // non-finite pose is rejected; mismatched array lengths use the shorter one
    CHECK(!control::select_heading_target({1, 2}, {0, 0}, nan, 0, 0, 3.0).valid);
    CHECK(!control::select_heading_target({1, 2}, {0, 0}, 0, 0, inf, 3.0).valid);
    auto t = control::select_heading_target({4, 8, 12}, {0}, 0, 0, 0, 3.0);
    CHECK(t.valid && near(t.x, 4.0));
  }
  {  // all_finite
    CHECK(control::all_finite({1.0, 2.0}));
    CHECK(!control::all_finite({1.0, nan}));
    CHECK(!control::all_finite({-inf}));
    CHECK(control::all_finite({}));
  }
  {  // cross-track error over several segments, with a repeated point
    const std::vector<double> x = {0, 10, 10, 10};
    const std::vector<double> y = {0, 0, 0, 10};
    CHECK(near(control::cross_track_error(x, y, 5, 1.5), 1.5));
    CHECK(near(std::fabs(control::cross_track_error(x, y, 8.5, 6)), 1.5));
  }

  // ---- Longitudinal mapping: more cases ------------------------------------------
  {  // zero command: both pedals released
    auto z = control::map_longitudinal(0.0);
    CHECK(near(z.throttle, 0.0) && near(z.brake, 0.0));
  }
  {  // throttle and brake are never both applied, and both stay in [0, 1]
    for (double u = -3.0; u <= 3.0; u += 0.05) {
      auto p = control::map_longitudinal(u);
      CHECK(p.throttle >= 0.0 && p.throttle <= 1.0);
      CHECK(p.brake >= 0.0 && p.brake <= 1.0);
      CHECK(p.throttle == 0.0 || p.brake == 0.0);
      if (u < 0.0) CHECK(p.brake > 0.0);
    }
  }
  {  // invalid commands brake
    for (double bad : {nan, inf, -inf}) {
      auto p = control::map_longitudinal(bad);
      CHECK(near(p.throttle, 0.0) && near(p.brake, 1.0));
    }
    auto sat = control::map_longitudinal(-50.0);
    CHECK(near(sat.brake, 1.0) && near(sat.throttle, 0.0));
  }

  // ---- Closed loop on simple plants (behaviour checks, NOT simulator evidence) ----
  {  // speed loop, first-order car: v' = 1.5 * throttle - 0.25 * v, sampled every 0.55 s
    PID pid;
    pid.Init(0.15, 0.05, 0.0, 1.0, -1.0);
    double v = 0.0, peak = 0.0;
    const double target = 3.0, dt = 0.55;
    for (int k = 0; k < 400; ++k) {
      const double u = step(pid, target - v, dt);
      const auto pedals = control::map_longitudinal(u);
      const double accel = 1.5 * pedals.throttle - 4.0 * pedals.brake - 0.25 * v;
      v = std::max(0.0, v + accel * dt);
      peak = std::max(peak, v);
      CHECK(std::isfinite(v));
    }
    CHECK(std::fabs(v - target) < 0.05);  // no steady-state error
    CHECK(peak < target * 1.25);          // bounded overshoot at the real control rate
  }
  {  // same loop with a 1.7 s sample gap in the middle: finite, bounded, recovers
    PID pid;
    pid.Init(0.15, 0.05, 0.0, 1.0, -1.0);
    double v = 0.0;
    for (int k = 0; k < 400; ++k) {
      const double dt = (k == 100) ? 1.7 : 0.55;
      const double u = step(pid, 3.0 - v, dt);
      CHECK(u <= 1.0 && u >= -1.0);
      const auto pedals = control::map_longitudinal(u);
      v = std::max(0.0, v + (1.5 * pedals.throttle - 4.0 * pedals.brake - 0.25 * v) * dt);
      CHECK(std::isfinite(v));
    }
    CHECK(std::fabs(v - 3.0) < 0.1);
  }
  {  // stopping: target drops to 0, the car brakes to rest, pedals never overlap
    PID pid;
    pid.Init(0.15, 0.05, 0.0, 1.0, -1.0);
    double v = 3.0;
    for (int k = 0; k < 200; ++k) {
      const double u = step(pid, 0.0 - v, 0.55);
      const auto pedals = control::map_longitudinal(u);
      CHECK(pedals.throttle == 0.0 || pedals.brake == 0.0);
      v = std::max(0.0, v + (1.5 * pedals.throttle - 4.0 * pedals.brake - 0.25 * v) * 0.55);
    }
    CHECK(v < 0.05);
  }
  {  // steering loop: heading' = 0.8 * steer (rad/s), 0.5 rad off, 0.55 s samples
    PID pid;
    pid.Init(0.7, 0.002, 0.05, 1.2, -1.2);
    double heading_error = 0.5;
    double worst = std::fabs(heading_error);
    for (int k = 0; k < 120; ++k) {
      const double u = step(pid, heading_error, 0.55);
      CHECK(std::fabs(u) <= 1.2);
      heading_error -= 0.8 * std::min(std::max(u, -1.0), 1.0) * 0.55;
      worst = std::max(worst, std::fabs(heading_error));
      CHECK(std::isfinite(heading_error));
    }
    CHECK(worst <= 0.5 + 1e-9);                // never gets worse than the start
    CHECK(std::fabs(heading_error) < 0.02);    // converges
  }

  if (failures == 0) std::cout << "All control tests passed\n";
  return failures == 0 ? 0 : 1;
}
