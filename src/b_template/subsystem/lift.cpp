#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <cmath>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

namespace {
    // Degrees of safety room inside each hard stop. The motors keep coasting a bit
    // after the cutoff, so this must be bigger than that overshoot.
    constexpr double MARGIN = 5.0;

    constexpr double LOWER_LIMIT = lc::BOTTOM + MARGIN;   // down() stops here (protects gears)
    constexpr double UPPER_LIMIT = lc::TOP - MARGIN;      // up() stops here (protects motors)
}

Lift::Lift()
    : lift_motors({-2, 14}, pros::MotorGearset::red),
      rot(lc::ROT_PORT) {}

void Lift::init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
}

double Lift::angle() const {
    const std::int32_t cd = rot.get_angle();
    if (cd == PROS_ERR) return std::nan("");
    double a = cd / 100.0;
    // If the arm ever dips below 0 deg the sensor wraps to ~359; treat that as "below the bottom"
    if (a > 0.5 * (lc::TOP + lc::BOTTOM + 360.0)) a -= 360.0;
    return a;
}

void Lift::up() {
    const double a = angle();
    if (std::isnan(a) || a >= UPPER_LIMIT) { stop(); return; }   // sensor fault also stops it
    lift_motors.move_voltage(12000);
}

void Lift::down() {
    const double a = angle();
    if (std::isnan(a) || a <= LOWER_LIMIT) { stop(); return; }
    lift_motors.move_voltage(-8000);
}

void Lift::stop() { lift_motors.brake(); }

} // namespace subsystem
} // namespace b_template