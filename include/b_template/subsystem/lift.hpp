#ifndef B_TEMPLATE_SUBSYSTEM_LIFT_HPP
#define B_TEMPLATE_SUBSYSTEM_LIFT_HPP

#include "main.h"

namespace b_template {
namespace subsystem {

class Lift {
public:
    Lift();
    void init();
    void up();      // call while "up" is held; stops at TOP
    void down();    // call while "down" is held; stops at BOTTOM
    void stop();    // brake hold
    double angle() const;   // degrees above the bottom (0 = bottom, RANGE = top), NaN on error

private:
    pros::MotorGroup lift_motors;
    pros::Rotation   rot;
};

} // namespace subsystem
} // namespace b_template

#endif
