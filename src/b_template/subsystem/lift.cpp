#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

namespace {
    // motors run on velocity control (red, up to 100 rpm), the rotation sensor handles the
    // limits and jam detection
    constexpr int    JOG_RPM = 60;

    // safety room before each hard stop
    constexpr double MARGIN = 3.0;

    // positions are degrees above the bottom (0 to RANGE)
    constexpr double LOWER_LIMIT = MARGIN;
    constexpr double UPPER_LIMIT = lc::RANGE - MARGIN;

    // slows down near both ends so it doesn't slam into the stops. speed drops with
    // sqrt(distance left) inside SLOW_ZONE
    constexpr double SLOW_ZONE = 25.0;
    constexpr int    MIN_RPM   = 12;

    // jam detection. the sensor is on the lift joint so it sees real movement even if the
    // gears skip. moving slower than STALL_DPS for STALL_MS = jammed, stop pushing.
    // STALL_DPS has to stay below the lift's speed at MIN_RPM
    constexpr double        STALL_DPS    = 4.0;
    constexpr std::uint32_t STALL_MS     = 150;
    constexpr std::uint32_t GRACE_MS     = 250; // ignore the start of a press while it speeds up
    constexpr std::uint32_t PRESS_GAP_MS = 50;

    // lower current going down so it can't push as hard into something. raise it if the lift
    // falls faster than it should near the bottom
    constexpr std::int32_t FULL_CURRENT_MA = 2500;
    constexpr std::int32_t DOWN_CURRENT_MA = 1500;

    constexpr double MOVE_TOL = 1.5; // deg

    // full speed far away, ramps down inside SLOW_ZONE
    double approach_rpm(double d, double top_rpm = JOG_RPM) {
        if (d >= SLOW_ZONE) return top_rpm;
        return std::max<double>(MIN_RPM, top_rpm * std::sqrt(d / SLOW_ZONE));
    }
}

Lift::Lift()
    : motors_({b_template::config::ports::LIFT_A, b_template::config::ports::LIFT_B},
                  pros::MotorGearset::red),
      rot_(lc::ROT_PORT),
      bottom_raw_(lc::BOTTOM) {}

bool Lift::init() {
    motors_.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    motors_.set_current_limit_all(FULL_CURRENT_MA);
    low_current_ = false;
    rot_.set_data_rate(5);

    const std::int32_t cd = rot_.get_angle();
    if (cd == PROS_ERR) {
        std::printf("[lift] can't read rotation sensor\n");
        return false;
    }
    const double raw = cd / 100.0;
    double off = raw - lc::BOTTOM; // shortest way around the 0/360 wrap
    while (off >   180.0) off -= 360.0;
    while (off <= -180.0) off += 360.0;
    if (std::fabs(off) <= lc::REZERO_TOLERANCE) {
        bottom_raw_ = raw;
        std::printf("[lift] zeroed at %.2f\n", raw);
        return true;
    }
    std::printf("[lift] not at bottom (%.1f deg off), using config zero\n", off);
    return false;
}

double Lift::angle() const {
    const std::int32_t cd = rot_.get_angle();
    if (cd == PROS_ERR) return std::nan("");
    // raw angle goes down as the lift goes up and wraps at 0/360, so measure from the bottom
    // and fold into (-180, 180]
    double p = bottom_raw_ - cd / 100.0;
    while (p >   180.0) p -= 360.0;
    while (p <= -180.0) p += 360.0;
    return p;
}

void Lift::set_low_current(bool low) {
    if (low == low_current_) return;
    motors_.set_current_limit_all(low ? DOWN_CURRENT_MA : FULL_CURRENT_MA);
    low_current_ = low;
}

bool Lift::check_jam(Dir dir, double a) {
    const std::uint32_t now = pros::millis();

    // a new press clears the jam
    if (dir != dir_ || now - last_call_ms_ > PRESS_GAP_MS) {
        dir_ = dir;
        press_start_ms_ = now;
        jammed_ = false;
        window_start_ms_ = now;
        window_start_angle_ = a;
    }
    last_call_ms_ = now;

    if (jammed_) return true;

    if (now - press_start_ms_ < GRACE_MS) {
        window_start_ms_ = now;
        window_start_angle_ = a;
        return false;
    }

    const std::uint32_t elapsed = now - window_start_ms_;
    if (elapsed >= STALL_MS) {
        const double progress = (dir == Dir::Up) ? a - window_start_angle_
                                                 : window_start_angle_ - a;
        if (progress < STALL_DPS * elapsed / 1000.0) jammed_ = true;
        window_start_ms_ = now;
        window_start_angle_ = a;
    }
    return jammed_;
}

void Lift::up() {
    const double a = angle();
    if (std::isnan(a) || a >= UPPER_LIMIT) { stop(); return; }
    if (check_jam(Dir::Up, a)) { stop(); return; }
    const double rpm = approach_rpm(UPPER_LIMIT - a);
    set_low_current(false);
    motors_.move_velocity(static_cast<int>(std::lround(rpm)));
}

void Lift::down() {
    const double a = angle();
    if (std::isnan(a) || a <= LOWER_LIMIT) { stop(); return; }
    if (check_jam(Dir::Down, a)) { stop(); return; }

    const double rpm = approach_rpm(a - LOWER_LIMIT);

    set_low_current(true);
    motors_.move_velocity(-static_cast<int>(std::lround(rpm)));
}

bool Lift::move_to(double deg, std::uint32_t timeout_ms, int max_rpm) {
    const double target = std::clamp(deg, LOWER_LIMIT, UPPER_LIMIT);
    const double top_rpm = (max_rpm > 0) ? std::clamp(max_rpm, MIN_RPM, MAX_RPM) : JOG_RPM;
    const std::uint32_t start = pros::millis();
    dir_ = Dir::None; // treat it as a new press so the jam check waits
    bool reached = false;

    while (pros::millis() - start < timeout_ms) {
        const double a = angle();
        if (std::isnan(a)) break;

        const double err = target - a;
        if (std::fabs(err) <= MOVE_TOL) { reached = true; break; }

        const Dir dir = (err > 0) ? Dir::Up : Dir::Down;
        if (check_jam(dir, a)) break;

        const int rpm = static_cast<int>(std::lround(approach_rpm(std::fabs(err), top_rpm)));
        set_low_current(dir == Dir::Down);
        motors_.move_velocity(dir == Dir::Up ? rpm : -rpm);
        pros::delay(10);
    }

    stop();
    return reached;
}

void Lift::stop() {
    set_low_current(false); // hold needs full current to keep the lift up
    motors_.brake();
}

}
}
