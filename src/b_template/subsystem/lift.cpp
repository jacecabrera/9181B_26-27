#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

namespace {
    // The motors are told a SPEED (rpm of the cartridge: +-100 for red) and the motor's own
    // velocity loop holds it under load. The sensor enforces the end stops and detects jams.
    constexpr int    JOG_RPM = 60;

    // Degrees of safety room inside each hard stop. Lower it once you see how far the lift
    // actually coasts after the cutoff.
    constexpr double MARGIN = 3.0;

    // Positions are degrees ABOVE THE BOTTOM: 0 at the bottom stop, RANGE at the top stop.
    constexpr double LOWER_LIMIT = MARGIN;                // down() stops here (protects gears)
    constexpr double UPPER_LIMIT = lc::RANGE - MARGIN;    // up() stops here (protects motors)

    // --- Soft landing (both ends) ---
    // Within SLOW_ZONE degrees of a limit the speed follows sqrt(distance), i.e. a constant
    // deceleration, so the lift eases onto the stop instead of slamming. MIN_RPM keeps it
    // from crawling forever right next to the limit.
    constexpr double SLOW_ZONE = 25.0;
    constexpr int    MIN_RPM   = 12;

    // --- Jam detection (both directions) ---
    // The rotation sensor is on the lift joint, so it reports real lift motion even when the
    // motors are spinning and the gears are skipping. If the lift moves slower than STALL_DPS
    // (deg/s at the lift) over a STALL_MS window, the press is latched as jammed and the
    // motors stop pushing. STALL_DPS must stay below the lift's speed at MIN_RPM.
    constexpr double        STALL_DPS    = 4.0;
    constexpr std::uint32_t STALL_MS     = 150;
    constexpr std::uint32_t GRACE_MS     = 250;   // ignore the spin-up at the start of a press
    constexpr std::uint32_t PRESS_GAP_MS = 50;    // no up()/down() call for this long = new press

    // --- Current limits ---
    // Going down, gravity does most of the work, so a lower limit caps how hard the motors can
    // shove into an obstacle before the jam check trips. The motors still need some current to
    // hold the lift BACK against gravity: if it drops faster than commanded near the bottom,
    // raise DOWN_CURRENT_MA.
    constexpr std::int32_t FULL_CURRENT_MA = 2500;   // V5 default
    constexpr std::int32_t DOWN_CURRENT_MA = 1500;

    // --- move_to() (autons) ---
    constexpr double MOVE_TOL = 1.5;   // deg: close enough to the target to stop

    // Speed for `d` degrees left to go: full JOG_RPM far away, then a sqrt ramp down to MIN_RPM
    // inside SLOW_ZONE (constant deceleration).
    double approach_rpm(double d, double top_rpm = JOG_RPM) {
        if (d >= SLOW_ZONE) return top_rpm;
        return std::max<double>(MIN_RPM, top_rpm * std::sqrt(d / SLOW_ZONE));
    }
}

Lift::Lift()
    : lift_motors({b_template::config::ports::LIFT_A, b_template::config::ports::LIFT_B},
                  pros::MotorGearset::red),
      rot(lc::ROT_PORT),
      bottom_raw_(lc::BOTTOM) {}

bool Lift::init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift_motors.set_current_limit_all(FULL_CURRENT_MA);
    low_current_ = false;
    rot.set_data_rate(5);

    const std::int32_t cd = rot.get_angle();
    if (cd == PROS_ERR) {
        std::printf("[lift] rotation sensor not readable at boot: config zero kept; the lift "
                    "won't move while the sensor can't be read\n");
        return false;
    }
    const double raw = cd / 100.0;
    double off = raw - lc::BOTTOM;                        // shortest way round the 0/360 seam
    while (off >   180.0) off -= 360.0;
    while (off <= -180.0) off += 360.0;
    if (std::fabs(off) <= lc::REZERO_TOLERANCE) {
        bottom_raw_ = raw;
        std::printf("[lift] bottom re-zeroed to %.2f (config %.2f)\n", raw, lc::BOTTOM);
        return true;
    }
    std::printf("[lift] WARNING raw %.2f is %.1f deg from BOTTOM %.2f: kept config zero. "
                "Start with the lift down.\n", raw, off, lc::BOTTOM);
    return false;
}

double Lift::angle() const {
    const std::int32_t cd = rot.get_angle();
    if (cd == PROS_ERR) return std::nan("");
    // The raw angle falls as the lift rises, and it wraps at 0/360 mid-travel, so measure how
    // far it has moved from the bottom reading and fold the result into (-180, 180].
    double p = bottom_raw_ - cd / 100.0;
    while (p >   180.0) p -= 360.0;
    while (p <= -180.0) p += 360.0;
    return p;                                             // 0 = bottom, RANGE = top
}

void Lift::set_low_current(bool low) {
    if (low == low_current_) return;                      // only write to the motors on change
    lift_motors.set_current_limit_all(low ? DOWN_CURRENT_MA : FULL_CURRENT_MA);
    low_current_ = low;
}

bool Lift::check_jam(Dir dir, double a) {
    const std::uint32_t now = pros::millis();

    // A new press (other direction, or the button was let go) clears the latch.
    if (dir != dir_ || now - last_call_ms_ > PRESS_GAP_MS) {
        dir_ = dir;
        press_start_ms_ = now;
        jammed_ = false;
        window_start_ms_ = now;
        window_start_angle_ = a;
    }
    last_call_ms_ = now;

    if (jammed_) return true;

    if (now - press_start_ms_ < GRACE_MS) {              // still accelerating from rest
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
    if (std::isnan(a) || a >= UPPER_LIMIT) { stop(); return; }   // sensor fault also stops it
    if (check_jam(Dir::Up, a)) { stop(); return; }
    const double rpm = approach_rpm(UPPER_LIMIT - a);     // ease into the top cutoff
    set_low_current(false);
    lift_motors.move_velocity(static_cast<int>(std::lround(rpm)));
}

void Lift::down() {
    const double a = angle();
    if (std::isnan(a) || a <= LOWER_LIMIT) { stop(); return; }
    if (check_jam(Dir::Down, a)) { stop(); return; }

    const double rpm = approach_rpm(a - LOWER_LIMIT);     // ease onto the bottom cutoff

    set_low_current(true);
    lift_motors.move_velocity(-static_cast<int>(std::lround(rpm)));
}

bool Lift::move_to(double deg, std::uint32_t timeout_ms, int max_rpm) {
    const double target = std::clamp(deg, LOWER_LIMIT, UPPER_LIMIT);
    const double top_rpm = (max_rpm > 0) ? std::clamp(max_rpm, MIN_RPM, MAX_RPM) : JOG_RPM;
    const std::uint32_t start = pros::millis();
    dir_ = Dir::None;          // always a fresh "press", so the jam check gets its grace period
    bool reached = false;

    while (pros::millis() - start < timeout_ms) {
        const double a = angle();
        if (std::isnan(a)) break;                         // sensor fault: give up and hold

        const double err = target - a;
        if (std::fabs(err) <= MOVE_TOL) { reached = true; break; }

        const Dir dir = (err > 0) ? Dir::Up : Dir::Down;
        if (check_jam(dir, a)) break;                     // stalled or skipping: stop pushing

        const int rpm = static_cast<int>(std::lround(approach_rpm(std::fabs(err), top_rpm)));
        set_low_current(dir == Dir::Down);
        lift_motors.move_velocity(dir == Dir::Up ? rpm : -rpm);
        pros::delay(10);
    }

    stop();
    return reached;
}

void Lift::stop() {
    set_low_current(false);   // HOLD needs full current to keep the lift up against gravity
    lift_motors.brake();
}

} // namespace subsystem
} // namespace b_template
