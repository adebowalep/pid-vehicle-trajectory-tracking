/**
 * @file control_utils.h
 * Small, simulator-independent helpers used by main.cpp. Header-only so they can
 * be unit tested without CARLA (see ../tests/test_control.cpp).
 *
 * Frame: all positions are CARLA world coordinates in metres. Angles are in
 * radians, measured with atan2(dy, dx). CARLA is left-handed (x forward,
 * y right), so a POSITIVE heading change is a turn to the RIGHT, which matches
 * the sign of CARLA's steer command.
 **/

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace control {

constexpr double kPi = 3.14159265358979323846;
// Points closer than this to each other (or to the car) give no usable direction.
constexpr double kMinPointDistance = 0.5;  // m

/* Wrap an angle to [-pi, pi], so that 179 deg -> -179 deg is a 2 deg error. */
inline double wrap_angle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline bool all_finite(const std::vector<double>& values) {
  for (double v : values) {
    if (!std::isfinite(v)) return false;
  }
  return true;
}

/* A trajectory is usable if the three arrays are non-empty, equal and finite. */
inline bool valid_trajectory(const std::vector<double>& x, const std::vector<double>& y,
                             const std::vector<double>& v) {
  return !x.empty() && x.size() == y.size() && x.size() == v.size() &&
         all_finite(x) && all_finite(y) && all_finite(v);
}

struct HeadingTarget {
  bool valid = false;    // false: no direction can be derived, do not steer
  double heading = 0.0;  // desired heading (rad)
  double x = 0.0;        // trajectory point the heading came from
  double y = 0.0;
};

/**
 * Choose where the car should be heading.
 *  1. The first trajectory point that is in front of the car and at least
 *     `lookahead` metres away.
 *  2. Otherwise the farthest point in front of the car.
 *  3. Otherwise (the car has passed the whole trajectory) the direction of the
 *     last non-degenerate path segment.
 * "In front" means a positive projection on the car's heading vector.
 */
inline HeadingTarget select_heading_target(const std::vector<double>& x_points,
                                           const std::vector<double>& y_points,
                                           double car_x, double car_y, double yaw,
                                           double lookahead) {
  HeadingTarget target;
  const std::size_t n = std::min(x_points.size(), y_points.size());
  if (n == 0 || !std::isfinite(car_x) || !std::isfinite(car_y) || !std::isfinite(yaw)) {
    return target;
  }

  double best_distance = kMinPointDistance;
  for (std::size_t k = 0; k < n; ++k) {
    const double dx = x_points[k] - car_x;
    const double dy = y_points[k] - car_y;
    const double distance = std::hypot(dx, dy);
    const bool in_front = dx * std::cos(yaw) + dy * std::sin(yaw) > 0.0;
    if (!in_front || !(distance >= best_distance)) continue;

    best_distance = distance;
    target.valid = true;
    target.x = x_points[k];
    target.y = y_points[k];
    target.heading = std::atan2(dy, dx);
    if (distance >= lookahead) return target;
  }
  if (target.valid) return target;

  for (std::size_t k = n - 1; k > 0; --k) {
    const double dx = x_points[k] - x_points[k - 1];
    const double dy = y_points[k] - y_points[k - 1];
    if (std::hypot(dx, dy) > 1e-3) {
      target.valid = true;
      target.x = x_points[k];
      target.y = y_points[k];
      target.heading = std::atan2(dy, dx);
      break;
    }
  }
  return target;
}

/**
 * Signed distance (m) from the car to the trajectory, positive when the car is
 * to the right of the path. Only used for evaluation, not for control. Returns
 * NaN if the car is not alongside any segment (before the start or past the end),
 * because the distance would then mostly measure longitudinal lag.
 */
inline double cross_track_error(const std::vector<double>& x_points,
                                const std::vector<double>& y_points,
                                double car_x, double car_y) {
  double best = std::numeric_limits<double>::quiet_NaN();
  const std::size_t n = std::min(x_points.size(), y_points.size());
  for (std::size_t k = 1; k < n; ++k) {
    const double sx = x_points[k] - x_points[k - 1];
    const double sy = y_points[k] - y_points[k - 1];
    const double length2 = sx * sx + sy * sy;
    if (length2 < 1e-6) continue;
    const double px = car_x - x_points[k - 1];
    const double py = car_y - y_points[k - 1];
    const double t = (px * sx + py * sy) / length2;
    if (t < 0.0 || t > 1.0) continue;
    const double distance = (sx * py - sy * px) / std::sqrt(length2);
    if (std::isnan(best) || std::fabs(distance) < std::fabs(best)) best = distance;
  }
  return best;
}

struct Pedals {
  double throttle;  // [0, 1]
  double brake;     // [0, 1]
};

/**
 * Split one signed command into the two pedals, so they are never both applied.
 * A non-finite command is treated as an emergency: brake.
 */
inline Pedals map_longitudinal(double command) {
  if (!std::isfinite(command)) return {0.0, 1.0};
  const double u = std::min(std::max(command, -1.0), 1.0);
  return u > 0.0 ? Pedals{u, 0.0} : Pedals{0.0, -u};
}

}  // namespace control
