#include "b_template/subsystem/claw.hpp"

namespace b_template {
namespace subsystem {

Claw::Claw(int port, bool reverse) : motor_(reverse ? -port : port) {}

void Claw::init() {
    motor_.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

void Claw::spin(int power) {
    motor_.move(power);
}

void Claw::stop() {
    motor_.move(0);
}

}
}