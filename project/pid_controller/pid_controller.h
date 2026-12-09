/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: December 11, 2020
 *      Author: Mathilde Badoual
 **********************************************/

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

/**
 * Discrete-time PID controller.
 *
 *   u = Kp * e + Ki * integral(e dt) + Kd * de/dt      (then clamped to limits)
 *
 * Sign convention: the caller passes e = reference - measurement, so a positive
 * error means "more output is needed" and there is NO leading minus sign.
 *
 * Use, once per control cycle:
 *   UpdateDeltaTime(dt);  UpdateError(e);  u = TotalError();
 */
class PID {
public:
    /* Intervals longer than this are treated as a gap, not as one sample (s). */
    static constexpr double kMaxDeltaTime = 1.0;

    /*
    * Constructor
    */
    PID();

    /*
    * Destructor.
    */
    virtual ~PID();

    /*
    * Initialize PID. Also clears all controller state.
    */
    void Init(double Kp, double Ki, double Kd, double output_lim_max, double output_lim_min);

    /*
    * Clear the error history and integral. Gains and limits are kept.
    */
    void Reset();

    /*
    * Update the PID error variables given cross track error.
    */
    void UpdateError(double cte);

    /*
    * Calculate the total PID output, saturated to the output limits.
    */
    double TotalError();

    /*
    * Update the delta time (seconds). Returns the interval that will actually be
    * used: new_delta_time if it is usable, otherwise 0.
    */
    double UpdateDeltaTime(double new_delta_time);

    /* Individual contributions to the output, for logging and analysis. */
    double PTerm() const { return kp_ * p_error_; }
    double ITerm() const { return ki_ * i_error_; }
    double DTerm() const { return kd_ * d_error_; }

private:
    /*
    * Errors
    */
    double p_error_;         // current error e
    double i_error_;         // integral of e over time
    double d_error_;         // rate of change of e
    double previous_error_;  // e at the previous timed sample
    bool has_previous_;      // false until the first sample (avoids a D spike)

    /*
    * Coefficients
    */
    double kp_;
    double ki_;
    double kd_;

    /*
    * Output limits
    */
    double output_lim_max_;
    double output_lim_min_;

    /*
    * Delta time
    */
    double delta_time_;  // seconds; 0 means "no usable interval this cycle"
    bool time_gap_;      // true after an implausibly long interval
};

#endif //PID_CONTROLLER_H
