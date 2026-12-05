#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <cmath>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

namespace {
    // The motors are told a SPEED (rpm of the cartridge: +-100 for red) and the motor's own
    // velocity loop holds it under load. The sensor only enforces the end stops.
    constexpr int    JOG_RPM = 60;

    // Degrees of safety room inside each hard stop. Lower it once you see how far the lift
    // actually coasts after the cutoff at JOG_RPM.
    constexpr double MARGIN = 3.0;

    // Positions are degrees ABOVE THE BOTTOM: 0 at the bottom stop, RANGE at the top stop.
    constexpr double LOWER_LIMIT = MARGIN;                // down() stops here (protects gears)
    constexpr double UPPER_LIMIT = lc::RANGE - MARGIN;    // up() stops here (protects motors)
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
    // The raw angle falls as the lift rises, and it wraps at 0/360 mid-travel, so measure how
    // far it has moved from the bottom reading and fold the result into (-180, 180].
    double p = lc::BOTTOM - cd / 100.0;
    while (p >   180.0) p -= 360.0;
    while (p <= -180.0) p += 360.0;
    return p;                                             // 0 = bottom, RANGE = top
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