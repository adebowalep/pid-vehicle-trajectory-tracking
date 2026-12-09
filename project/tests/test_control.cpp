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

  if (failures == 0) std::cout << "All control tests passed\n";
  return failures == 0 ? 0 : 1;
}
