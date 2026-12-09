/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: December 11, 2020
 *      Author: Mathilde Badoual
 **********************************************/

#include "pid_controller.h"

#include <algorithm>
#include <cmath>

constexpr double PID::kMaxDeltaTime;  // needed by C++14 if it is odr-used

PID::PID() { Init(0.0, 0.0, 0.0, 0.0, 0.0); }

PID::~PID() {}

void PID::Init(double Kpi, double Kii, double Kdi, double output_lim_maxi, double output_lim_mini) {
   kp_ = Kpi;
   ki_ = Kii;
   kd_ = Kdi;
   // Tolerate limits passed in the wrong order instead of producing nonsense.
   output_lim_max_ = std::max(output_lim_maxi, output_lim_mini);
   output_lim_min_ = std::min(output_lim_maxi, output_lim_mini);
   Reset();
}

void PID::Reset() {
   p_error_ = 0.0;
   i_error_ = 0.0;
   d_error_ = 0.0;
   previous_error_ = 0.0;
   has_previous_ = false;
   delta_time_ = 0.0;
   time_gap_ = false;
}

void PID::UpdateError(double cte) {
   // A NaN or infinite error must never reach the integral: it would stay there.
   if (!std::isfinite(cte)) {
      p_error_ = 0.0;
      d_error_ = 0.0;
      has_previous_ = false;
      return;
   }

   p_error_ = cte;

   // Derivative: change in error over elapsed time. It is zero on the first
   // sample (there is no history) and whenever the interval is unusable.
   d_error_ = (has_previous_ && delta_time_ > 0.0)
                  ? (cte - previous_error_) / delta_time_
                  : 0.0;

   // Integral: accumulated error * time, with conditional-integration
   // anti-windup. If the output is already past a limit and this sample would
   // push it further past, do not accumulate it.
   if (delta_time_ > 0.0) {
      const double candidate = i_error_ + cte * delta_time_;
      const double output = kp_ * p_error_ + ki_ * candidate + kd_ * d_error_;
      const double push = ki_ * cte;
      const bool winding_up = (output > output_lim_max_ && push > 0.0) ||
                              (output < output_lim_min_ && push < 0.0);
      if (!winding_up) {
         i_error_ = candidate;
      }
   }

   // With a zero interval (same simulation time stamp) keep the older sample, so
   // the next derivative spans the whole change. After a long gap, restart.
   if (!has_previous_ || delta_time_ > 0.0 || time_gap_) {
      previous_error_ = cte;
      has_previous_ = true;
   }
}

double PID::TotalError() {
   const double control = PTerm() + ITerm() + DTerm();
   return std::min(std::max(control, output_lim_min_), output_lim_max_);
}

double PID::UpdateDeltaTime(double new_delta_time) {
   time_gap_ = std::isfinite(new_delta_time) && new_delta_time > kMaxDeltaTime;
   const bool usable = std::isfinite(new_delta_time) && new_delta_time > 0.0 && !time_gap_;
   delta_time_ = usable ? new_delta_time : 0.0;
   return delta_time_;
}
