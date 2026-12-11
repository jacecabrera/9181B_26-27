#ifndef B_TEMPLATE_SUBSYSTEM_CLAW_HPP
#define B_TEMPLATE_SUBSYSTEM_CLAW_HPP

#include "main.h"

namespace b_template {
namespace subsystem {

class Claw {
private:
    pros::v5::Motor claw_motor;
    // No stall cut-off on purpose: the claw keeps full power so it keeps gripping. Holding it
    // stalled for long stretches heats the motor, which lowers its torque.

public:
    Claw(int port, bool reverse = false);
    void init();               // call once from initialize()
    void spin(int power);      // -127..127
    void stop();
};

} // namespace subsystem
} // namespace b_template

#endif