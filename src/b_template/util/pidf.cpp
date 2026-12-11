#include "b_template/util/pidf.hpp"
#include <cmath>
#include <algorithm>

namespace b_template {
namespace util {

PIDF::PIDF(double kP, double kI, double kD, double kF, double kG, double starti, double max_i)
    : kP_(kP), kI_(kI), kD_(kD), kF_(kF), kG_(kG), starti_(starti), max_i_(max_i) {}

void PIDF::set_target(double target) {
    target_ = target;
}

double PIDF::compute(double current, double target_vel, double dt) {
    if (dt <= 0.0) return compute_error(target_ - current, target_vel);

    error_ = target_ - current;
    if (meas_primed_) {
        double raw = -(current - prev_meas_) / dt; // d on measurement so target_ changes don't spike it
        d_filt_ = d_alpha_ * raw + (1.0 - d_alpha_) * d_filt_;
    } else {
        d_filt_ = 0.0;
    }
    prev_meas_ = current;
    meas_primed_ = true;
    derivative_ = d_filt_;

    if (primed_ && ((error_ > 0.0) != (prev_error_ > 0.0))) integral_ = 0.0;
    prev_error_ = error_;
    primed_ = true;

    const double ff = target_vel * kF_ + kG_;
    const double unsat = error_ * kP_ + integral_ * kI_ + derivative_ * kD_ + ff;
    const bool pushing_sat = out_limit_ > 0.0 && std::fabs(unsat) > out_limit_
                             && ((unsat > 0.0) == (error_ > 0.0));

    if (kI_ == 0.0) integral_ = 0.0;
    else if (starti_ > 0.0 && std::fabs(error_) >= starti_) integral_ = 0.0;
    else if (!pushing_sat) integral_ += error_ * dt;
    if (max_i_ > 0.0) integral_ = std::clamp(integral_, -max_i_, max_i_);

    return error_ * kP_ + integral_ * kI_ + derivative_ * kD_ + ff;
}
void PIDF::set_output_limit(double l) { out_limit_ = l; }
void PIDF::set_derivative_filter(double a) { d_alpha_ = std::clamp(a, 0.01, 1.0); }

double PIDF::compute_error(double err, double target_vel) {
    error_ = err;
    if (primed_ && ((error_ > 0.0) != (prev_error_ > 0.0))) integral_ = 0.0;

    if (kI_ == 0.0) {
        integral_ = 0.0;
    } else if (starti_ == 0.0 || std::fabs(error_) < starti_) {
        integral_ += error_;
    } else {
        integral_ = 0.0;
    }
    if (max_i_ > 0.0) integral_ = std::clamp(integral_, -max_i_, max_i_);

    derivative_ = primed_ ? (error_ - prev_error_) : 0.0;
    prev_error_ = error_;
    primed_ = true;

    double feedback = (error_ * kP_) + (integral_ * kI_) + (derivative_ * kD_);
    double feedforward = (target_vel * kF_) + kG_;
    return feedback + feedforward;
}

double PIDF::update(double err, double dt) {
    if (!(dt > 0.0)) dt = 0.01;

    if (primed_) {
        const double raw = (err - prev_error_) / dt;
        d_filt_ = d_alpha_ * raw + (1.0 - d_alpha_) * d_filt_;
    } else {
        d_filt_ = 0.0;
    }
    derivative_ = d_filt_;

    if (primed_ && ((err > 0.0) != (prev_error_ > 0.0))) integral_ = 0.0; // crossed the target_
    error_ = err;
    prev_error_ = err;
    primed_ = true;

    const double unsat = err * kP_ + integral_ * kI_ + derivative_ * kD_ + kG_;
    const bool saturated = out_limit_ > 0.0 && std::fabs(unsat) >= out_limit_
                           && ((unsat > 0.0) == (err > 0.0));

    if (kI_ == 0.0 || (starti_ > 0.0 && std::fabs(err) >= starti_)) integral_ = 0.0;
    else if (!saturated) integral_ += err * dt;
    if (max_i_ > 0.0) integral_ = std::clamp(integral_, -max_i_, max_i_);

    return err * kP_ + integral_ * kI_ + derivative_ * kD_ + kG_;
}

void PIDF::reset() {
    error_ = 0.0;
    prev_error_ = 0.0;
    integral_ = 0.0;
    derivative_ = 0.0;
    primed_ = false;
    d_filt_ = 0.0;
    prev_meas_ = 0.0;
    meas_primed_ = false;
}
void PIDF::set_constants(double kP, double kI, double kD, double kF, double kG, double starti, double max_i) {
    kP_ = kP;
    kI_ = kI;
    kD_ = kD;
    kF_ = kF;
    kG_ = kG;
    starti_ = starti;
    max_i_ = max_i;
}

double PIDF::get_target() const { return target_; }
double PIDF::get_error() const { return error_; }

}
}