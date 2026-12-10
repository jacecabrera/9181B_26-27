#include "b_template/util/pidf.hpp"
#include <cmath>
#include <algorithm>

namespace b_template {
namespace utils {

PIDF::PIDF(double kP, double kI, double kD, double kF, double kG, double starti, double max_i)
    : kP(kP), kI(kI), kD(kD), kF(kF), kG(kG), starti(starti), max_i(max_i) {}

void PIDF::set_target(double target) {
    this->target = target;
    //reset();
}

double PIDF::compute(double current, double target_vel, double dt) {
    if (dt <= 0.0) return compute_error(target - current, target_vel);  // legacy

    error = target - current;
    if (meas_primed) {
        double raw = -(current - prev_meas) / dt;          // D on measurement: no kick
        d_filt = d_alpha * raw + (1.0 - d_alpha) * d_filt;
    } else d_filt = 0.0;
    prev_meas = current; meas_primed = true; derivative = d_filt;

    if (primed && ((error > 0.0) != (prev_error > 0.0))) integral = 0.0;
    prev_error = error; primed = true;

    const double ff = target_vel * kF + kG;
    const double unsat = error * kP + integral * kI + derivative * kD + ff;
    const bool pushing_sat = out_limit > 0.0 && std::fabs(unsat) > out_limit
                             && ((unsat > 0.0) == (error > 0.0));

    if (kI == 0.0) integral = 0.0;
    else if (starti > 0.0 && std::fabs(error) >= starti) integral = 0.0;
    else if (!pushing_sat) integral += error * dt;
    if (max_i > 0.0) integral = std::clamp(integral, -max_i, max_i);

    return error * kP + integral * kI + derivative * kD + ff;
}
void PIDF::set_output_limit(double l) { out_limit = l; }
void PIDF::set_derivative_filter(double a) { d_alpha = std::clamp(a, 0.01, 1.0); }

double PIDF::compute_error(double err, double target_vel) {
    error = err;
    if (primed && ((error > 0.0) != (prev_error > 0.0))) integral = 0.0;

    if (kI == 0.0) {
        integral = 0.0;
    } else if (starti == 0.0 || std::fabs(error) < starti) {
        integral += error;
    } else {
        integral = 0.0;
    }
    if (max_i > 0.0) integral = std::clamp(integral, -max_i, max_i);

    derivative = primed ? (error - prev_error) : 0.0;
    prev_error = error;
    primed = true;

    double feedback = (error * kP) + (integral * kI) + (derivative * kD);
    double feedforward = (target_vel * kF) + kG;
    return feedback + feedforward;
}

double PIDF::update(double err, double dt) {
    if (!(dt > 0.0)) dt = 0.01;

    if (primed) {
        const double raw = (err - prev_error) / dt;
        d_filt = d_alpha * raw + (1.0 - d_alpha) * d_filt;
    } else {
        d_filt = 0.0;
    }
    derivative = d_filt;

    if (primed && ((err > 0.0) != (prev_error > 0.0))) integral = 0.0;   // crossed the target
    error = err;
    prev_error = err;
    primed = true;

    const double unsat = err * kP + integral * kI + derivative * kD + kG;
    const bool saturated = out_limit > 0.0 && std::fabs(unsat) >= out_limit
                           && ((unsat > 0.0) == (err > 0.0));

    if (kI == 0.0 || (starti > 0.0 && std::fabs(err) >= starti)) integral = 0.0;
    else if (!saturated) integral += err * dt;
    if (max_i > 0.0) integral = std::clamp(integral, -max_i, max_i);

    return err * kP + integral * kI + derivative * kD + kG;
}

void PIDF::reset() {
    error = 0.0;
    prev_error = 0.0;
    integral = 0.0;
    derivative = 0.0;
    primed = false;
    d_filt = 0.0;
    prev_meas = 0.0;
    meas_primed = false;
}
void PIDF::set_constants(double kP, double kI, double kD, double kF, double kG, double starti, double max_i) {
    this->kP = kP;
    this->kI = kI;
    this->kD = kD;
    this->kF = kF;
    this->kG = kG;
    this->starti = starti;
    this->max_i = max_i;
}

double PIDF::get_target() const { return target; }
double PIDF::get_error() const { return error; }

} //namespace utils
} //namespace b_template