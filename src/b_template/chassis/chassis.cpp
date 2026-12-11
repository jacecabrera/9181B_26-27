#include "b_template/chassis/chassis.hpp"
#include "b_template/util/math_utils.hpp"
#include "b_template/util/tuning.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace b_template {
namespace chassis {

namespace {
    double wrap180(double a) {
        while (a > 180.0)  a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
    constexpr double MAX_MV = FULL_SPEED;
    constexpr std::uint32_t LOOP_MS = 10;
    constexpr double DT = LOOP_MS / 1000.0;
    constexpr double MAX_HEADING_MV = 6000.0; // max heading correction

    // smoothing on the drive speed estimate
    constexpr double SPEED_FILTER = 0.5;

    // switch to the motor encoders if the tracking wheel misses this many reads in a row
    constexpr int WHEEL_LOST_LOOPS = 3;

    // prints a warning if the tracking wheel and motors disagree a lot (wheel backwards or
    // wrong diameter in config)
    constexpr double WHEEL_CHECK_IN = 3.0;
    constexpr double WHEEL_MIN_RATIO = 0.5;
    constexpr double WHEEL_MAX_RATIO = 1.5;

    // battery compensation, read once at the start of each move
    double volt_scale() {
        if (!config::VOLTAGE_COMP) return 1.0;
        const std::int32_t mv = pros::battery::get_voltage();
        if (mv == PROS_ERR || mv <= 0) return 1.0;
        return std::clamp(config::NOMINAL_BATTERY_MV / mv, 0.85, 1.15);
    }

    // if a side goes over max, shift both down so the heading correction isn't lost
    void drive_sides(pros::MotorGroup& l, pros::MotorGroup& r, double left_mv, double right_mv) {
        const double hi = std::max(left_mv, right_mv);
        const double lo = std::min(left_mv, right_mv);
        if (hi > MAX_MV)       { left_mv -= hi - MAX_MV; right_mv -= hi - MAX_MV; }
        else if (lo < -MAX_MV) { left_mv += -MAX_MV - lo; right_mv += -MAX_MV - lo; }
        l.move_voltage(static_cast<std::int32_t>(std::clamp(left_mv,  -MAX_MV, MAX_MV)));
        r.move_voltage(static_cast<std::int32_t>(std::clamp(right_mv, -MAX_MV, MAX_MV)));
    }

    class ExitTracker {
    public:
        explicit ExitTracker(const ExitConditions& c) : c_(c) {}

        // true when the move should end, why says which condition
        bool update(double abs_err, double speed, ExitReason& why) {
            const bool slow = speed < c_.stop_speed;
            const bool in_small = abs_err < c_.small_error;

            small_ms_ = (in_small && slow) ? small_ms_ + LOOP_MS : 0;
            if (in_small && slow && small_ms_ >= c_.small_ms) { why = ExitReason::Settled; return true; }

            const bool large_on = c_.large_ms > 0 && c_.large_error > 0.0;
            large_ms_ = (large_on && abs_err < c_.large_error) ? large_ms_ + LOOP_MS : 0;
            if (large_on && large_ms_ >= c_.large_ms) { why = ExitReason::LargeWindow; return true; }

            // only counts as stalled outside the large window, close but stopped is handled by large
            const bool stall_on = c_.stall_ms > 0;
            const bool outside = large_on ? abs_err >= c_.large_error : !in_small;
            stall_ms_ = (stall_on && slow && outside) ? stall_ms_ + LOOP_MS : 0;
            if (stall_on && stall_ms_ >= c_.stall_ms) { why = ExitReason::Stalled; return true; }
            return false;
        }

    private:
        ExitConditions c_;
        std::uint32_t small_ms_ = 0, large_ms_ = 0, stall_ms_ = 0;
    };

    // min_mv for chaining, and a minimum push when the robot stops short
    double shape_output(double out, double err, bool slow, double small_error,
                        double min_mv, double stiction_mv) {
        if (min_mv > 0.0 && std::fabs(out) < min_mv) out = std::copysign(min_mv, err);
        if (slow && std::fabs(err) >= small_error && std::fabs(out) < stiction_mv)
            out = std::copysign(stiction_mv, err);
        return out;
    }

    bool is_settled(ExitReason r) {
        return r == ExitReason::Settled || r == ExitReason::LargeWindow || r == ExitReason::EarlyExit;
    }
}

const char* exit_code(ExitReason r) {
    switch (r) {
        case ExitReason::Settled:     return "OK";
        case ExitReason::LargeWindow: return "LG";
        case ExitReason::EarlyExit:   return "EE";
        case ExitReason::Stalled:     return "ST";
        case ExitReason::Timeout:     return "TO";
        case ExitReason::SensorFault: return "SF";
    }
    return "??";
}

Chassis::Chassis(pros::MotorGroup& left_motors, pros::MotorGroup& right_motors, pros::Imu& imu)
    : left_motors_(left_motors), right_motors_(right_motors), imu_(imu) {}

double Chassis::avg_position(pros::MotorGroup& g) const {
    double sum = 0.0; int n = 0;
    for (double p : g.get_position_all()) if (std::isfinite(p) && p != PROS_ERR_F) { sum += p; ++n; }
    return n ? sum / n : std::nan("");
}

void Chassis::set_tracking_wheel(pros::Rotation* wheel, double diameter_in, double right_offset_in) {
    track_wheel_ = wheel;
    track_diameter_ = diameter_in;
    track_offset_ = right_offset_in;
}

// distance the center of the robot has moved. turning moves an off-center wheel, so that
// part gets added back (same as odom)
bool Chassis::wheel_travel_in(double& inches) const {
    if (!track_wheel_ || track_diameter_ <= 0.0) return false;
    const std::int32_t raw = track_wheel_->get_position();
    const double rot = imu_.get_rotation();
    if (raw == PROS_ERR || !std::isfinite(rot) || rot == PROS_ERR_F) return false;
    const double wheel = raw / 100.0 / 360.0 * math::PI * track_diameter_;
    inches = wheel + track_offset_ * math::deg_to_rad(rot);
    return std::isfinite(inches);
}

MoveResult Chassis::drive_distance(double target_inches, DriveOptions opt) {
    const double deg_per_inch = math::dist_to_encoder(1.0, config::WHEEL_DIAMETER, config::GEAR_RATIO);
    const double dir = (target_inches >= 0.0) ? 1.0 : -1.0;
    const double max_mv = std::clamp(opt.max_mv, 0.0, MAX_MV);
    const double scale = volt_scale();

    util::PIDF pid = tuning::drive_pid();
    pid.reset();
    util::PIDF heading_pid = tuning::heading_pid();
    heading_pid.reset();
    ExitTracker exits(opt.exits);

    left_motors_.tare_position_all();
    right_motors_.tare_position_all();

    const double hold = std::isfinite(opt.heading)   ? opt.heading
                      : std::isfinite(chain_heading_) ? chain_heading_
                      : imu_.get_heading();
    chain_heading_ = std::nan("");

    const double cruise_mv = std::clamp(opt.cruise_mv, 0.0, max_mv);
    bool cruising = cruise_mv > 0.0;

    double wheel_start = 0.0;
    bool use_wheel = wheel_travel_in(wheel_start);
    if (!use_wheel && track_wheel_)
        std::printf("[drive] no tracking wheel, using motors\n");
    double last_wheel_pos = 0.0;
    int wheel_misses = 0;
    bool warned_ratio = false;
    double wheel_ratio = std::nan("");

    double prev_out = carry_mv_;
    carry_mv_ = 0.0;
    double prev_pos = 0.0;
    double speed = 0.0;
    double err = target_inches;

    MoveResult res;
    res.exit = ExitReason::Timeout;
    const std::uint32_t start = pros::millis();
    std::uint32_t loop_time = start;

    while (pros::millis() - start < opt.timeout_ms) {
        const double motor_pos = (avg_position(left_motors_) + avg_position(right_motors_)) / 2.0
                                 / deg_per_inch;
        double pos = motor_pos;
        if (use_wheel) {
            double now_in;
            if (wheel_travel_in(now_in)) {
                last_wheel_pos = now_in - wheel_start;
                wheel_misses = 0;
            } else {
                ++wheel_misses; // one missed read just reuses the last value
            }
            pos = last_wheel_pos;

            if (wheel_misses >= WHEEL_LOST_LOOPS) {
                std::printf("[drive] lost tracking wheel, using motors\n");
                use_wheel = false;
                pos = motor_pos;
                pid.reset(); // reset so d doesn't spike when the source changes
                prev_pos = pos;
            } else if (std::isfinite(motor_pos) && std::fabs(motor_pos) > WHEEL_CHECK_IN) {
                wheel_ratio = pos / motor_pos;
                if (!warned_ratio && (wheel_ratio < WHEEL_MIN_RATIO || wheel_ratio > WHEEL_MAX_RATIO)) {
                    std::printf("[drive] wheel/motor ratio %.2f, check tracking wheel\n", wheel_ratio);
                    warned_ratio = true;
                }
            }
        }
        if (!std::isfinite(pos)) { res.exit = ExitReason::SensorFault; break; }

        speed = SPEED_FILTER * std::fabs(pos - prev_pos) / DT + (1.0 - SPEED_FILTER) * speed;
        prev_pos = pos;
        err = target_inches - pos;
        res.overshoot = std::max(res.overshoot, -dir * err);

        // pid runs while cruising too so d already knows the speed at the handoff
        double out = std::clamp(pid.update(err, DT), -max_mv, max_mv);
        if (cruising && dir * err <= DRIVE_HANDOFF_IN) cruising = false;
        if (cruising) out = dir * cruise_mv;

        const bool slow = speed < opt.exits.stop_speed;
        if (!cruising)
            out = shape_output(out, err, slow, opt.exits.small_error, opt.min_mv, config::DRIVE_STICTION_MV);

        // slew only limits speeding up, never braking
        if (config::DRIVE_SLEW_MV_PER_S > 0.0 && out * prev_out >= 0.0 &&
            std::fabs(out) > std::fabs(prev_out)) {
            const double step = config::DRIVE_SLEW_MV_PER_S * DT;
            out = std::clamp(out, prev_out - step, prev_out + step);
        }
        prev_out = out;

        // positive heading error = robot pointing left, so speed up the left side
        double corr = 0.0;
        const double h = imu_.get_heading();
        if (std::isfinite(hold) && std::isfinite(h)) {
            const double herr = wrap180(hold - h);
            corr = std::clamp(heading_pid.update(herr, DT), -MAX_HEADING_MV, MAX_HEADING_MV);
            res.max_heading_error = std::max(res.max_heading_error, std::fabs(herr));
            res.final_heading_error = std::fabs(herr);
        }
        drive_sides(left_motors_, right_motors_, (out + corr) * scale, (out - corr) * scale);

        if (opt.early_exit > 0.0 && std::fabs(err) < opt.early_exit) {
            res.exit = ExitReason::EarlyExit;
            carry_mv_ = out;
            break;
        }
        ExitReason why;
        if (exits.update(std::fabs(err), speed, why)) { res.exit = why; break; }
        pros::Task::delay_until(&loop_time, LOOP_MS);
    }
    if (res.exit != ExitReason::EarlyExit) {
        left_motors_.brake();
        right_motors_.brake();
    }

    res.settled = is_settled(res.exit);
    res.final_error = std::fabs(err);
    res.time_ms = pros::millis() - start;
    std::printf("[drive] %+.1f in: %s (%s), wheel/motor %.2f, err %.2f in, overshoot %.2f in, "
                "heading max %.2f deg, %lu ms\n",
                target_inches, exit_code(res.exit), use_wheel ? "tracking wheel" : "motor encoders",
                wheel_ratio, res.final_error, res.overshoot, res.max_heading_error,
                static_cast<unsigned long>(res.time_ms));
    return res;
}

MoveResult Chassis::turn_to_angle(double target_heading, TurnOptions opt) {
    return run_turn(target_heading, false, TurnMode::Point, opt);
}

MoveResult Chassis::turn_by(double degrees, TurnOptions opt) {
    return run_turn(degrees, true, TurnMode::Point, opt);
}

MoveResult Chassis::swing_to_angle(double target_heading, Side moving, TurnOptions opt) {
    return run_turn(target_heading, false, moving == Side::Left ? TurnMode::SwingLeft : TurnMode::SwingRight, opt);
}

MoveResult Chassis::swing_by(double degrees, Side moving, TurnOptions opt) {
    return run_turn(degrees, true, moving == Side::Left ? TurnMode::SwingLeft : TurnMode::SwingRight, opt);
}

MoveResult Chassis::run_turn(double target, bool relative, TurnMode mode, const TurnOptions& opt) {
    const bool swing = mode != TurnMode::Point;
    util::PIDF pid = swing ? tuning::swing_pid() : tuning::turn_pid();
    pid.reset();
    ExitTracker exits(opt.exits);
    const double max_mv = std::clamp(opt.max_mv, 0.0, MAX_MV);
    const double stiction = swing ? config::SWING_STICTION_MV : config::TURN_STICTION_MV;
    const double scale = volt_scale();
    carry_mv_ = 0.0;
    chain_heading_ = std::nan("");

    // the held side needs hold mode to pivot on
    pros::MotorGroup* held = (mode == TurnMode::SwingLeft)  ? &right_motors_
                           : (mode == TurnMode::SwingRight) ? &left_motors_ : nullptr;
    const pros::MotorBrake held_mode = held ? held->get_brake_mode() : pros::MotorBrake::hold;
    if (held) { held->set_brake_mode_all(pros::MotorBrake::hold); held->brake(); }

    MoveResult res;
    res.exit = ExitReason::Timeout;
    const std::uint32_t start = pros::millis();
    std::uint32_t loop_time = start;
    double first_sign = 0.0;
    double err = 0.0;

    // relative turns use the unwrapped rotation so 360+ works and the direction is kept
    const double start_rot = imu_.get_rotation();
    const double start_heading = imu_.get_heading();
    if (relative && (!std::isfinite(start_rot) || start_rot == PROS_ERR_F ||
                     !std::isfinite(start_heading) || start_heading == PROS_ERR_F)) {
        res.exit = ExitReason::SensorFault;
        if (held) held->set_brake_mode_all(held_mode);
        std::printf("[turn] imu error, skipped\n");
        return res;
    }
    const double target_rot = start_rot + target;
    const double target_heading = relative
        ? std::fmod(std::fmod(start_heading + target, 360.0) + 360.0, 360.0)
        : target;

    while (pros::millis() - start < opt.timeout_ms) {
        const double heading = relative ? imu_.get_rotation() : imu_.get_heading();
        const double rate = imu_.get_gyro_rate().z;
        if (!std::isfinite(heading) || !std::isfinite(rate) ||
            heading == PROS_ERR_F || rate == PROS_ERR_F) { res.exit = ExitReason::SensorFault; break; }

        err = relative ? target_rot - heading : wrap180(target - heading);
        if (first_sign == 0.0 && err != 0.0) first_sign = (err > 0.0) ? 1.0 : -1.0;
        res.overshoot = std::max(res.overshoot, -first_sign * err);

        double out = std::clamp(pid.update(err, DT), -max_mv, max_mv);
        const bool slow = std::fabs(rate) < opt.exits.stop_speed;
        out = shape_output(out, err, slow, opt.exits.small_error, opt.min_mv, stiction);
        out = std::clamp(out, -max_mv, max_mv) * scale;

        // positive error = clockwise
        switch (mode) {
            case TurnMode::Point:
                left_motors_.move_voltage(static_cast<std::int32_t>(out));
                right_motors_.move_voltage(static_cast<std::int32_t>(-out));
                break;
            case TurnMode::SwingLeft:
                left_motors_.move_voltage(static_cast<std::int32_t>(out));
                break;
            case TurnMode::SwingRight:
                right_motors_.move_voltage(static_cast<std::int32_t>(-out));
                break;
        }

        if (opt.early_exit > 0.0 && std::fabs(err) < opt.early_exit) {
            res.exit = ExitReason::EarlyExit;
            chain_heading_ = std::fmod(std::fmod(target_heading, 360.0) + 360.0, 360.0);
            break;
        }
        ExitReason why;
        if (exits.update(std::fabs(err), std::fabs(rate), why)) { res.exit = why; break; }
        pros::Task::delay_until(&loop_time, LOOP_MS);
    }
    if (res.exit != ExitReason::EarlyExit) {
        left_motors_.brake();
        right_motors_.brake();
    }
    if (held) held->set_brake_mode_all(held_mode);

    res.settled = is_settled(res.exit);
    res.final_error = std::fabs(err);
    res.time_ms = pros::millis() - start;
    std::printf("[%s] to %.1f deg: %s, err %.2f deg, overshoot %.2f deg, %lu ms\n",
                swing ? "swing" : "turn", target_heading, exit_code(res.exit), res.final_error,
                res.overshoot, static_cast<unsigned long>(res.time_ms));
    return res;
}


}
}
