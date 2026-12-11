#pragma once

namespace b_template {
namespace util {

class PIDF {
public:
    // kF = velocity feedforward, kG = constant feedforward (gravity).
    // starti = error below which the integral builds, max_i = integral cap
    PIDF(double kP, double kI, double kD, double kF = 0.0, double kG = 0.0, double starti = 0.0, double max_i = 0.0);

    void set_target(double target);

    // compute() and compute_error() are the older per-loop versions, the chassis uses update()
    double compute(double current, double target_vel = 0.0, double dt = 0.0);
    void set_output_limit(double limit); // turns on anti windup
    void set_derivative_filter(double alpha); // 1 = no filter
    double get_integral() const { return integral_; }
    double compute_error(double err, double target_vel = 0.0);

    // per second pid step on an error. integral resets when the error changes sign and stops
    // building while the output is maxed out. no d term on the first call after reset()
    double update(double err, double dt);

    void reset();

    void set_constants(double kP, double kI, double kD, double kF = 0.0, double kG = 0.0, double starti = 0.0, double max_i = 0.0);

    double get_target() const;
    double get_error() const;

private:
    double kP_, kI_, kD_, kF_, kG_;
    double starti_, max_i_;
    double target_ = 0.0;
    double error_ = 0.0;
    double prev_error_ = 0.0;
    double integral_ = 0.0;
    double derivative_ = 0.0;
    bool primed_ = false;
    double out_limit_ = 0.0;
    double d_alpha_ = 1.0;
    double d_filt_ = 0.0;
    double prev_meas_ = 0.0;
    bool meas_primed_ = false;
};

}
}

