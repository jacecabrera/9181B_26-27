#include "b_template/chassis/chassis.hpp"
#include "b_template/util/math_utils.hpp"
#include "b_template/util/tuning.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>

namespace b_template {
namespace chassis {

namespace {
    double wrap180(double a) {
        while (a > 180.0)  a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
    constexpr double MAX_MV = 12000.0;
    constexpr double MIN_TURN_MV = 1000.0;   // set from the test below
    constexpr double TURN_TOL_DEG = 0.5;
    constexpr double STILL_DPS = 10.0;

    constexpr double DRIVE_TOL_DEG = 15.0;          // motor degrees, settle window for drives
    constexpr double MAX_HEADING_MV = 6000.0;       // cap on the straight-line correction

    // Sends left/right voltages; if one side would pass MAX_MV, shifts both sides by the excess
    // so the difference between them (the heading correction) is kept.
    void drive_sides(pros::MotorGroup& l, pros::MotorGroup& r, double left_mv, double right_mv) {
        const double hi = std::max(left_mv, right_mv);
        const double lo = std::min(left_mv, right_mv);
        if (hi > MAX_MV)       { left_mv -= hi - MAX_MV; right_mv -= hi - MAX_MV; }
        else if (lo < -MAX_MV) { left_mv += -MAX_MV - lo; right_mv += -MAX_MV - lo; }
        l.move_voltage(static_cast<std::int32_t>(std::clamp(left_mv,  -MAX_MV, MAX_MV)));
        r.move_voltage(static_cast<std::int32_t>(std::clamp(right_mv, -MAX_MV, MAX_MV)));
    }
}

Chassis::Chassis(pros::MotorGroup& left_motors, pros::MotorGroup& right_motors, pros::IMU& imu)
    : left_motors(left_motors), right_motors(right_motors), imu(imu) {}

double Chassis::avg_position(pros::MotorGroup& g) const {
    double sum = 0.0; int n = 0;
    for (double p : g.get_position_all()) if (std::isfinite(p)) { sum += p; ++n; }
    return n ? sum / n : std::nan("");
}

MoveResult Chassis::drive_distance(double target_inches, utils::PIDF drive_pidf, double timeout_ms,
                                   double heading_deg) {
    const double deg_per_inch = math::dist_to_encoder(1.0, config::WHEEL_DIAMETER, config::GEAR_RATIO);
    const double target_deg = target_inches * deg_per_inch;
    const double dir = (target_deg >= 0.0) ? 1.0 : -1.0;
    drive_pidf.reset();
    drive_pidf.set_target(target_deg);
    left_motors.tare_position_all();
    right_motors.tare_position_all();

    // Heading to hold: the one given, or wherever the robot points right now.
    const double hold = std::isfinite(heading_deg) ? heading_deg : imu.get_heading();
    utils::PIDF heading_pidf = tuning::heading_pid();
    heading_pidf.reset();

    MoveResult res;
    std::uint32_t start = pros::millis();
    int settled_ms = 0;

    while (pros::millis() - start < timeout_ms) {
        double pos = (avg_position(left_motors) + avg_position(right_motors)) / 2.0;
        if (!std::isfinite(pos)) break;

        double out = std::clamp(drive_pidf.compute(pos), -MAX_MV, MAX_MV);
        res.overshoot = std::max(res.overshoot, dir * (pos - target_deg) / deg_per_inch);

        // Heading correction: positive error = robot is left of the held heading, so speed up
        // the left side and slow the right (same sign convention as turn_to_angle).
        double corr = 0.0;
        const double h = imu.get_heading();
        if (std::isfinite(hold) && std::isfinite(h)) {
            const double herr = wrap180(hold - h);
            corr = std::clamp(heading_pidf.compute_error(herr), -MAX_HEADING_MV, MAX_HEADING_MV);
            res.max_heading_error = std::max(res.max_heading_error, std::fabs(herr));
            res.final_heading_error = std::fabs(herr);
        }
        drive_sides(left_motors, right_motors, out + corr, out - corr);

        settled_ms = (std::fabs(drive_pidf.get_error()) < DRIVE_TOL_DEG) ? settled_ms + 10 : 0;
        if (settled_ms >= 60) { res.settled = true; break; }
        pros::delay(10);
    }
    left_motors.brake();
    right_motors.brake();

    res.final_error = std::fabs(drive_pidf.get_error()) / deg_per_inch;
    res.time_ms = pros::millis() - start;
    return res;
}

MoveResult Chassis::turn_to_angle(double target_heading, utils::PIDF turn_pidf, double timeout_ms) {
    turn_pidf.reset();
    MoveResult res;
    std::uint32_t start = pros::millis();
    int settled_ms = 0;
    double first_sign = 0.0;
    double err = 0.0;

    while (pros::millis() - start < timeout_ms) {
        double heading = imu.get_heading();
        double rate = imu.get_gyro_rate().z;          // deg/s
        if (!std::isfinite(heading) || !std::isfinite(rate)) break;

        err = wrap180(target_heading - heading);
        if (first_sign == 0.0 && err != 0.0) first_sign = (err > 0.0) ? 1.0 : -1.0;
        res.overshoot = std::max(res.overshoot, -first_sign * err);
        double out = turn_pidf.compute_error(err);

        bool still = std::fabs(rate) < STILL_DPS;
        if (still && std::fabs(err) > TURN_TOL_DEG && std::fabs(out) < MIN_TURN_MV)
            out = std::copysign(MIN_TURN_MV, err);     // push only when stopped short
        out = std::clamp(out, -MAX_MV, MAX_MV);

        left_motors.move_voltage(static_cast<std::int32_t>(out));
        right_motors.move_voltage(static_cast<std::int32_t>(-out));

        settled_ms = (std::fabs(err) < TURN_TOL_DEG && still) ? settled_ms + 10 : 0;
        if (settled_ms >= 50) { res.settled = true; break; }
        pros::delay(10);
    }
    left_motors.brake();
    right_motors.brake();

    res.final_error = std::fabs(err);
    res.time_ms = pros::millis() - start;
    return res;
}

} // namespace chassis
} // namespace b_template
