#include "b_template/subsystem/claw.hpp"

namespace b_template {
namespace subsystem {

// Constructor implementation
Claw::Claw(int port, bool reverse) : claw_motor(reverse ? -port : port) {}

void Claw::init() {
    claw_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

void Claw::spin(int power) {
    claw_motor.move(power);
}

void Claw::stop() {
    claw_motor.move(0);
}

} // namespace subsystem
} // namespace b_template