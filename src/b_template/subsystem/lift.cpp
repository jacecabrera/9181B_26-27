#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <cmath>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

namespace {
    // Phase 1: the motors are told a SPEED (rpm of the cartridge: +-100 for red) and the
    // motor's own velocity loop holds it under load. The sensor only enforces the end stops.
    constexpr int    JOG_RPM = 60;

    // Degrees of safety room inside each hard stop. Lower it once you see how far the lift
    // actually coasts after the cutoff at JOG_RPM.
    constexpr double MARGIN = 3.0;

    constexpr double LOWER_LIMIT = lc::BOTTOM + MARGIN;   // down() stops here (protects gears)
    constexpr double UPPER_LIMIT = lc::TOP - MARGIN;      // up() stops here (protects motors)
}

Lift::Lift()
    : lift_motors({-2, 14}, pros::MotorGearset::red),
      rot(lc::ROT_PORT) {}

void Lift::init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    rot.set_data_rate(5);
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
    lift_motors.move_velocity(JOG_RPM);
}

void Lift::down() {
    const double a = angle();
    if (std::isnan(a) || a <= LOWER_LIMIT) { stop(); return; }
    lift_motors.move_velocity(-JOG_RPM);
}

void Lift::stop() { lift_motors.brake(); }

} // namespace subsystem
} // namespace b_template