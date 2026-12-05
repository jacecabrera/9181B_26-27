#include "b_template/subsystem/lift.hpp"
#include "config.hpp"
#include <cmath>

namespace lc = b_template::config::lift;

namespace b_template {
namespace subsystem {

Lift::Lift()
    : lift_motors({-2, 14}, pros::MotorGearset::red),
      rot(lc::ROT_PORT) {}

void Lift::init() {
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
}

double Lift::angle() const {
    const std::int32_t cd = rot.get_angle();
    return cd == PROS_ERR ? std::nan("") : cd / 100.0;
}

void Lift::up() {
    const double a = angle();
    if (std::isnan(a) || a >= lc::TOP) stop();
    else lift_motors.move_voltage(12000);
}

void Lift::down() {
    const double a = angle();
    if (std::isnan(a) || a <= lc::BOTTOM) stop();
    else lift_motors.move_voltage(-8000);
}

void Lift::stop() { lift_motors.brake(); }

} // namespace subsystem
} // namespace b_template
